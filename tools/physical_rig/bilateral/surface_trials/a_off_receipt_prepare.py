"""Add an immediate A_OFF receipt before DDS/log finalization; no motor I/O."""
import hashlib
from pathlib import Path
import shutil


def install(parent,destination):
    parent,destination=Path(parent),Path(destination)
    names=[]
    for line in(parent/'SOURCE-SHA256.txt').read_text().splitlines():
        digest,name=line.split('  ',1);names.append(name)
        assert hashlib.sha256((parent/name).read_bytes()).hexdigest()==digest
    shutil.copytree(parent,destination)
    p=destination/'plan_stream.cpp';s=p.read_text()
    before='''        reason = event.reason;
        break;  // A is reported already disabled. No normal NEUTRAL is sent.'''
    after=r'''        reason = event.reason;
        // The gate is terminal before this receipt. No further target is sent.
        // Final DDS acknowledgments and log finalization still determine DONE.
        std::cout << std::setprecision(17) << "{\"type\":\"OFF_RECEIVED\",\"client_id\":" << json(config.client)
                  << ",\"release_trigger\":" << release_trigger
                  << ",\"release_received\":" << release_received << "}" << std::endl;
        break;  // A is reported already disabled. No normal NEUTRAL is sent.'''
    assert s.count(before)==1;s=s.replace(before,after);p.write_text(s)
    (destination/'SOURCE-SHA256.txt').write_text(''.join(hashlib.sha256((destination/name).read_bytes()).hexdigest()+'  '+name+'\n'for name in names))
