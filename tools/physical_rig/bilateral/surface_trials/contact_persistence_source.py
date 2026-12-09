"""Generate an isolated simulation candidate from a pinned margin header.

The caller owns source manifests/build closure and all model/raw audits. No
live source is changed by this adapter, and it provides no hardware admission.
"""
from pathlib import Path


def install_header(path, *, enabled=True):
    path = Path(path)
    text = path.read_text()

    def replace(before, after):
        nonlocal text
        if text.count(before) != 1:
            raise ValueError('Unexpected margin detector source: '+before[:80])
        text = text.replace(before, after)

    replace('      o.receive - previous->receive >= .020)) histories_[i].clear();',
            '      o.receive - previous->receive >= .020)) { histories_[i].clear(); long_histories_[i].clear(); }')
    replace('    if (event_) return event_;', '''    long_histories_[i].push_back(o);
    if (long_histories_[i].size() > 128) long_histories_[i].pop_front();
    for (auto & h : long_histories_)
      while (!h.empty() && h.front().receive < *now_ - .100) h.pop_front();
    if (event_) return event_;''')
    replace('    Event candidate{*now_, *now_ - go_, 0., {}};', '''    if (persistence_enabled) {
      for (size_t a = 0; a < 3; ++a) {
        const auto & h = long_histories_[a];
        if (h.size() < 40 || *now_ - h.front().receive < .095 ||
            *now_ - h.back().receive >= .005) return event_;
        for (const auto & p : h) if (!p.valid || !p.active) return event_;
        if ((a == 2 ? -sign_ : sign_) * (h.back().position-h.front().position)
            < 2 * position_bin - 1e-8) return event_;
      }
    }
    Event candidate{*now_, *now_ - go_, 0., {}};''')
    replace('  std::array<std::deque<Observation>, 3> histories_;',
            '  static constexpr bool persistence_enabled = '+str(enabled).lower()+';\n'
            '  std::array<std::deque<Observation>, 3> histories_, long_histories_;')
    path.chmod(0o644)
    path.write_text(text)
