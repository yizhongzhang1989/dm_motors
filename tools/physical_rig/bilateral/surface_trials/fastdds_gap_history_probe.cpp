// Private RTPS-only regression: two stored samples separated by a large hole.
// No ROS motor messages. Discovery disabled, UDP restricted to local loopback.
#include <fastdds/rtps/RTPSDomain.h>
#include <fastdds/rtps/participant/RTPSParticipant.h>
#include <fastdds/rtps/attributes/RTPSParticipantAttributes.h>
#include <fastdds/rtps/writer/StatefulWriter.h>
#include <fastdds/rtps/history/WriterHistory.h>
#include <fastdds/rtps/builtin/data/ReaderProxyData.h>
#include <fastdds/rtps/transport/UDPv4TransportDescriptor.h>
#include <fastrtps/utils/IPLocator.h>
#include <sys/socket.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#include <unistd.h>
#include <cerrno>
#include <chrono>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <iomanip>
#include <iostream>

using namespace eprosima::fastrtps::rtps;
static void check(bool value) {if (!value) {std::cerr << "probe invariant failed\n";std::abort();}}
class SparseHistory : public WriterHistory {
public:
    explicit SparseHistory(const HistoryAttributes& attributes) : WriterHistory(attributes) {}
    void skip_to(uint64_t last_sequence) {
        std::lock_guard<eprosima::fastrtps::RecursiveTimedMutex> lock(*mp_mutex);
        check(m_lastCacheChangeSeqNum.to64long() < last_sequence);
        m_lastCacheChangeSeqNum = SequenceNumber_t(last_sequence);
    }
};
int main(int argc, char** argv) {
    const char* domain=std::getenv("ROS_DOMAIN_ID");
    check(argc==2 && domain && !std::strcmp(domain,"209"));
    std::string prefix(argv[1]);check(!prefix.empty() && prefix[0]=='/');
    check(access((prefix+"-timings.csv").c_str(),F_OK)!=0);
    check(access((prefix+"-packets.csv").c_str(),F_OK)!=0);
    std::ofstream timings(prefix+"-timings.csv"),packets(prefix+"-packets.csv");
    check(timings.good() && packets.good());
    timings << "span,repeat,wall_ns,history_size,first,last\n";
    packets << "span,repeat,hex\n";
    for (uint64_t span : {4096ULL,1000000ULL,8535950ULL,12000000ULL}) {
        int socket_fd=socket(AF_INET,SOCK_DGRAM|SOCK_NONBLOCK,0);check(socket_fd>=0);
        sockaddr_in address{};address.sin_family=AF_INET;address.sin_addr.s_addr=htonl(INADDR_LOOPBACK);
        check(bind(socket_fd,reinterpret_cast<sockaddr*>(&address),sizeof(address))==0);
        socklen_t address_size=sizeof(address);
        check(getsockname(socket_fd,reinterpret_cast<sockaddr*>(&address),&address_size)==0);
        RTPSParticipantAttributes participant_attributes;
        participant_attributes.builtin.discovery_config.discoveryProtocol=DiscoveryProtocol_t::NONE;
        participant_attributes.useBuiltinTransports=false;
        auto transport=std::make_shared<eprosima::fastdds::rtps::UDPv4TransportDescriptor>();
        transport->interfaceWhiteList.push_back("127.0.0.1");
        participant_attributes.userTransports.push_back(transport);
        auto* participant=RTPSDomain::createParticipant(209,participant_attributes);check(participant);
        HistoryAttributes history_attributes;history_attributes.payloadMaxSize=16;
        history_attributes.initialReservedCaches=8;history_attributes.maximumReservedCaches=8;
        SparseHistory history(history_attributes);
        WriterAttributes attributes;
        attributes.endpoint.reliabilityKind=RELIABLE;
        attributes.endpoint.durabilityKind=TRANSIENT_LOCAL;
        attributes.times.initialHeartbeatDelay=eprosima::fastrtps::Duration_t(3600,0);
        attributes.times.heartbeatPeriod=eprosima::fastrtps::Duration_t(3600,0);
        auto* writer=dynamic_cast<StatefulWriter*>(RTPSDomain::createRTPSWriter(participant,attributes,&history));
        check(writer);
        auto add=[&] {
            auto* change=writer->new_change([] {return uint32_t(4);},ALIVE);check(change);
            change->serializedPayload.length=4;
            std::memset(change->serializedPayload.data,0,4);
            check(history.add_change(change));
        };
        add();history.skip_to(span+1);add();
        check(history.getHistorySize()==2);
        check(writer->get_seq_num_min().to64long()==1 && writer->get_seq_num_max().to64long()==span+2);
        ReaderProxyData reader(1,0);
        auto guid=participant->getGuid();guid.guidPrefix.value[0]^=0x40;
        guid.entityId=EntityId_t(0x00001104);reader.guid(guid);reader.isAlive(true);
        reader.m_qos.m_reliability.kind=eprosima::fastrtps::RELIABLE_RELIABILITY_QOS;
        reader.m_qos.m_durability.kind=eprosima::fastrtps::TRANSIENT_LOCAL_DURABILITY_QOS;
        Locator_t locator;locator.kind=LOCATOR_KIND_UDPv4;locator.port=ntohs(address.sin_port);
        IPLocator::setIPv4(locator,"127.0.0.1");reader.add_unicast_locator(locator);
        check(writer->matched_reader_add(reader));
        for(unsigned repeat=0;repeat<3;++repeat) {
            const auto start=std::chrono::steady_clock::now();
            check(writer->send_periodic_heartbeat());
            const auto end=std::chrono::steady_clock::now();
            timings << span << ',' << repeat << ','
                << std::chrono::duration_cast<std::chrono::nanoseconds>(end-start).count() << ','
                << history.getHistorySize() << ',' << writer->get_seq_num_min().to64long()
                << ',' << writer->get_seq_num_max().to64long() << '\n';
            unsigned captured=0;unsigned char buffer[65536];
            while(true) {
                ssize_t n=recv(socket_fd,buffer,sizeof(buffer),0);
                if(n<0) {check(errno==EAGAIN || errno==EWOULDBLOCK);break;}
                check(++captured<=1000);
                packets << std::dec << span << ',' << repeat << ',';
                for(ssize_t i=0;i<n;++i) {packets << std::hex << std::setfill('0') << std::setw(2) << unsigned(buffer[i]);}
                packets << std::dec << '\n';
            }
            check(captured>0);
        }
        check(writer->matched_reader_remove(guid));
        check(RTPSDomain::removeRTPSWriter(writer));
        check(RTPSDomain::removeRTPSParticipant(participant));close(socket_fd);
    }
    RTPSDomain::stopAll();check(timings.good() && packets.good());
}
