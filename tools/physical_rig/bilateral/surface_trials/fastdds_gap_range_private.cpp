// Private-domain candidate for the Fast DDS 2.6.12 history GAP traversal.
// The caller already owns the writer lock. Retain the original history,
// reader selection, GAP encoding, flush behavior, and heartbeat scheduling.
#include <fastdds/rtps/writer/StatefulWriter.h>
#include <fastdds/rtps/history/WriterHistory.h>
#include "BoundedRTPSGapBuilder.hpp"
#include <cstdlib>
#include <cstring>
#include <fcntl.h>
#include <unistd.h>

namespace {
__attribute__((constructor)) void private_domain_only() {
    const char* domain = std::getenv("ROS_DOMAIN_ID");
    if (domain && !std::strcmp(domain, "209")) {
        return;
    }
#ifdef DM_GAP_RANGE_LIVE_B
    // A separate, explicitly selected build may run only in the recorded B
    // driver. Root also pins the binary/library/config hashes and process
    // identity before the disabled transition; never set a global preload.
    const char* selected=std::getenv("DM_GAP_RANGE_SCOPE");
    const char* publication=std::getenv("RMW_FASTRTPS_PUBLICATION_MODE");
    if (domain && !std::strcmp(domain,"0") && selected &&
        !std::strcmp(selected,"dm-b-gap-range-20261120-v1") && publication &&
        !std::strcmp(publication,"ASYNCHRONOUS")) {
        char exe[4096];ssize_t n=readlink("/proc/self/exe",exe,sizeof(exe)-1);
        if(n>0) {
            exe[n]=0;
            if(!std::strcmp(exe,DM_GAP_RANGE_B_PROGRAM)) {
                char args[8192];int fd=open("/proc/self/cmdline",O_RDONLY);
                if(fd>=0) {
                    ssize_t size=read(fd,args,sizeof(args));close(fd);
                    if(size>0 && size<static_cast<ssize_t>(sizeof(args)) && !args[size-1]) {
                        for(ssize_t i=0;i<size;) {
                            const size_t length=std::strlen(args+i);
                            if(!std::strcmp(args+i,"__ns:=/motor_2")) {return;}
                            i+=length+1;
                        }
                    }
                }
            }
        }
    }
#endif
    _exit(125);
}
}

namespace eprosima { namespace fastrtps { namespace rtps {
void StatefulWriter::add_gaps_for_holes_in_history_(RTPSMessageGroup& group)
{
    const SequenceNumber_t first = get_seq_num_min();
    const SequenceNumber_t last = get_seq_num_max();
    if (SequenceNumber_t::unknown() != first &&
            last.to64long() - first.to64long() + 1 != mp_history->getHistorySize())
    {
        BoundedRTPSGapBuilder gaps(group);
        History::const_iterator current = mp_history->changesBegin();
        SequenceNumber_t previous = (*current)->sequenceNumber + 1;
        ++current;
        while (current != mp_history->changesEnd())
        {
            gaps.add_range(previous, (*current)->sequenceNumber);
            previous = (*current)->sequenceNumber + 1;
            ++current;
        }
        gaps.flush();
    }
}
}}}
