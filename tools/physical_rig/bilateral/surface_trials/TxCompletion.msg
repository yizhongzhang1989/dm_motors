# Finite witness of one synchronous host send that returned successfully.
# This is neither CAN acknowledgement nor device application confirmation.
# Observer delivery may drop; dispatch_id gaps must never be silently inferred.
std_msgs/Header header
string token
string client_name
uint64 epoch
uint64 request_sequence
# 0 authenticated submitted TX; 1 registered source withdrawal; 2 shutdown.
# Generated withdrawal/shutdown has request_sequence=0, not a fictional TX.
uint8 origin
uint8 priority
bool active
uint64 dispatch_id
uint64 submitted_steady
uint64 selected_steady
uint64 expires_steady
uint64 send_started_steady
uint64 send_completed_steady
can_bus/Frame frame
