"""Full synthetic file entry for complete unloaded following evidence."""
import json
from pathlib import Path
import tempfile
import unittest
import unloaded_burden_following as following
from test_unloaded_burden_capture import fixture


def prepare(root):
    s = fixture(root, True)
    c = following.capture
    audit = c.read(s['physical_audit'])
    def replace(key, value, lines=False):
        old = s[key]
        p = Path(old['path'])
        p.write_text(''.join(json.dumps(x)+'\n' for x in value) if lines else json.dumps(value))
        s[key] = c.reference(p)
        audit['evidence'] = [s[key] if x == old else x for x in audit['evidence']]
    rows = c.records(s['feedback'])
    count = {a:0 for a in (1, 2, 3)}
    origins = {}
    for row in rows:
        a = row['axis'];count[a] += 1;row['feedback_count'] = count[a]
        origins.setdefault(a, row['position'])
    replace('feedback', rows, True)
    parent = c.read(s['parent_result']);parent['controller_source'] = 'fixture_controller'
    replace('parent_result', parent)
    states = [dict(controller_source='fixture_controller', phase=3, direction=1,
                   origin_a=origins[1], origin_b=origins[2], host_time=100.+i*.01)
              for i in range(-6, 2607)]
    p = root/'bilateral.jsonl';p.write_text(''.join(json.dumps(x)+'\n' for x in states))
    r = root/'recorder-result.json';r.write_text(json.dumps(dict(files={'bilateral.jsonl':dict(size=p.stat().st_size,sha256=c.reference(p)['sha256'])})))
    audit['evidence'].append(c.reference(r))
    ap = Path(s['physical_audit']['path']);ap.write_text(json.dumps(audit));s['physical_audit'] = c.reference(ap)
    replay = c.read(s['controller_replay']);inp = Path(replay['actual_inputs']['path'])
    inp.write_text(json.dumps(dict(actual=s['physical_audit'],origins=[origins[1],origins[2]])))
    replay['actual_inputs'] = c.reference(inp)
    rp = Path(s['controller_replay']['path']);rp.write_text(json.dumps(replay));s['controller_replay'] = c.reference(rp)
    return s


class FollowingTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory(prefix='burden-following-software-')
        self.spec = prepare(Path(self.tmp.name)/'active')

    def tearDown(self):
        self.tmp.cleanup()

    def test_complete_outbound_and_return_use_original_caps(self):
        r = following.assess(self.spec)
        self.assertTrue(r['passed'], str(r))
        self.assertEqual([x['window'] for x in r['windows']], [[0.,8.5],[14.,17.9],[19.,21.]])
        self.assertTrue(all(x['native']['declared_motion_completed'] for x in r['windows']))
        self.assertFalse(r['complete_cycle_qualified'])

    def test_changed_controller_state_recording_is_rejected(self):
        p = Path(self.spec['feedback']['path']).parent/'bilateral.jsonl'
        p.write_text(p.read_text()+'{}\n')
        with self.assertRaisesRegex(ValueError, 'recording changed'):
            following.assess(self.spec)

    def test_wrong_lifecycle_origin_is_rejected(self):
        c = following.capture
        r = c.read(self.spec['controller_replay']);p = Path(r['actual_inputs']['path'])
        value = c.read(r['actual_inputs']);value['origins'][0] += .01
        p.write_text(json.dumps(value));r['actual_inputs'] = c.reference(p)
        rp = Path(self.spec['controller_replay']['path']);rp.write_text(json.dumps(r))
        self.spec['controller_replay'] = c.reference(rp)
        with self.assertRaisesRegex(ValueError, 'controller coordinates changed'):
            following.assess(self.spec)


if __name__ == '__main__':
    unittest.main()
