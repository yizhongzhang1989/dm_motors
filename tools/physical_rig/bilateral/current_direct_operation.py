#!/usr/bin/env python3
"""Prepare/check/start/status/stop one reviewed finite direct-master session."""
import importlib.util
from pathlib import Path
import sys
from current_operating_request import read,reference,STATUS


def main():
 state_path=Path(sys.argv[sys.argv.index('--state')+1])if '--state'in sys.argv else STATUS
 if any(word in sys.argv for word in ('stop','status')) and '--request'in sys.argv:
  request=read(reference(sys.argv[sys.argv.index('--request')+1]));review=read(request['entry_review'])
 else:
  state=read(reference(state_path));review=read(state['current_direct_master_entry_review'])
 if review.get('public_entry')!=reference(__file__)or review.get('physical_entry_review_passed')is not True:
  raise ValueError('No matching reviewed finite direct entry is selected')
 source=review['workflow']
 if reference(source['path'])!=source:raise ValueError('Selected direct workflow changed')
 path=Path(source['path']);sys.path.insert(0,str(path.parent))
 spec=importlib.util.spec_from_file_location('current_direct_workflow',path)
 module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module);module.main()

if __name__=='__main__':main()
