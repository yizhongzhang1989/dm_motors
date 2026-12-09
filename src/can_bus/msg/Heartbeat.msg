string token
uint64 epoch
uint64 sequence
bool quiet
bool fault
uint64 sent_steady
# A fallback confirmed for the client's current device mode. The broker may
# send it on source loss; this must never be a registered disable frame.
bool neutral_frame_valid
can_bus/Frame neutral_frame
