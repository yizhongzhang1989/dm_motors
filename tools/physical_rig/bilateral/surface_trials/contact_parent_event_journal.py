"""Install the bounded diagnostic journal without changing physical cleanup."""


def finalize_event_journal(journal, result):
    """Called only after the original stop loops, child reaping and raw closure."""
    try:
        result['event_journal'] = journal.flush_after_cleanup(
            control_loop_finished=True, stop_attempts_complete=True,
            physical_off=result.get('parent_stop_confirmed') is True,
            children_reaped=all(result.get(name+'_reaped') is True
                                for name in ('producer', 'monitor', 'recorder')))
    except Exception as error:
        result['cleanup_errors'].append('Event journal finalization: '+repr(error))
        result['event_journal'] = journal.report()
    result['execution_complete'] = (result['execution_complete'] and
        not result['cleanup_errors'] and result['event_journal']['qualified'])


def transform(source):
    replacements = [
        ("sys.path.insert(0, str(Path(__file__).resolve().parent))\n",
         "sys.path.insert(0, str(Path(__file__).resolve().parent))\n"
         "from contact_deferred_event_journal import DeferredEventJournal\n"
         "from contact_parent_event_journal import finalize_event_journal\n"),
        ("    journal = (output / 'events.jsonl').open('x', buffering=1)\n",
         "    journal = DeferredEventJournal((output / 'events.jsonl').open('x', buffering=1), sys.stdout)\n"),
        ("        journal.write(json.dumps(row, allow_nan=False) + '\\n')\n"
         "        print(json.dumps(row, allow_nan=False), flush=True)\n",
         "        journal.append(row)\n"),
        ("        result['execution_complete'] = result['execution_complete'] and not result['cleanup_errors']\n"
         "        try:\n            (output / 'result.json')",
         "        result['execution_complete'] = result['execution_complete'] and not result['cleanup_errors']\n"
         "        finalize_event_journal(journal, result)\n"
         "        try:\n            (output / 'result.json')")]
    result = source
    for old, new in replacements:
        if result.count(old) != 1 or new in result:
            raise ValueError('Parent event journal source anchor differs')
        result = result.replace(old, new)
    # Reversibility guards every untouched byte, including cleanup and pipes.
    restored = result
    for old, new in reversed(replacements):
        if restored.count(new) != 1:
            raise ValueError('Parent journal replacement ambiguous')
        restored = restored.replace(new, old)
    if restored != source:
        raise ValueError('Unrelated parent code changed')
    return result
