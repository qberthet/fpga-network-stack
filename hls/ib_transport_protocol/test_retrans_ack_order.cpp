/************************************************
Copyright (c) 2019, Systems Group, ETH Zurich.
All rights reserved.

Redistribution and use in source and binary forms, with or without modification,
are permitted provided that the following conditions are met:

1. Redistributions of source code must retain the above copyright notice,
this list of conditions and the following disclaimer.

2. Redistributions in binary form must reproduce the above copyright notice,
this list of conditions and the following disclaimer in the documentation
and/or other materials provided with the distribution.

3. Neither the name of the copyright holder nor the names of its contributors
may be used to endorse or promote products derived from this software
without specific prior written permission.

THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS" AND
ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO,
THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE DISCLAIMED.
IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO,
PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION)
HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE,
EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
************************************************/

// Unit test for the order of a request and its ACK in the retransmitter. The TX path queues a
// request's insert, and the packet can go out and its ACK come back while the insert still waits
// in the TX path's insert FIFOs. The ACK must not be handled first: it would find nothing to
// release, and its request, inserted afterwards, would only complete with a later ACK, which at the
// end of a burst never comes. A full table must not hold the ACK back, as only an ACK can free it.
// The test drives the retransmitter alone.

/* Build and run from the repository root, with the Vitis HLS headers:
     mkdir -p build && sed -e 's/${DATA_WIDTH}/64/' -e 's/${ROCE_STACK_MAX_QPS}/256/' \
         -e 's/${PMTU_RDMA}/4096/' hls/rocev2/rocev2_config.hpp.in > build/rocev2_config.hpp
     g++ -std=c++14 -I$XILINX_HLS/include -Ihls -Ihls/ib_transport_protocol -Ibuild \
         hls/ib_transport_protocol/test_retrans_ack_order.cpp -o build/test_retrans_ack_order \
         && build/test_retrans_ack_order
*/

// The stack, and the opcode helpers it uses
#include "ib_transport_protocol.cpp"
#include "ib_utils.cpp"

#include <cstdio>

namespace
{

stream<retransUpdate> upd("upd");
stream<retransRdInit> rd_init("rd_init");
stream<retransmission> rx_req("rx_req");
stream<retransmission> timer_req("timer_req");
stream<retransEntry> insert("insert");
stream<retransEvent> events("events");
stream<ackMeta> completions("completions");
stream<bool> rx_rsp("rx_rsp"); // the retransmitter's answers to rx_ibh_fsm, not checked here

int completed = 0;

void step(int cycles)
{
	for (int i = 0; i < cycles; i++)
	{
		retransmitter<0>(upd, rd_init, rx_req, timer_req, insert, events, rx_rsp, completions);
		while (!rx_rsp.empty())
			rx_rsp.read();
		while (!rd_init.empty())
			rd_init.read();
		while (!completions.empty())
		{
			completions.read();
			completed++;
		}
	}
}

void request(ap_uint<16> qpn, ap_uint<24> psn)
{
	insert.write(retransEntry(qpn, psn, RC_RDMA_WRITE_ONLY, 0x1000, 0x2000, 256, 1, 0, 0));
}

int failures = 0;

void check(const char* what, int expected)
{
	std::printf("%s: %d completion(s), expected %d: %s\n", what, completed, expected, completed == expected ? "ok" : "FAIL");
	if (completed != expected)
		failures++;
	completed = 0;
}

} // namespace

int main()
{
	// The free list fills, one entry per cycle
	step(META_TABLE_SIZE + 10);

	// The ACK of the last of 16 requests arrives with their inserts still queued
	for (int i = 0; i < 16; i++)
		request(1, 100 + i);
	upd.write(retransUpdate(1, 115, RC_ACK));
	step(1000);
	check("ACK with its inserts queued", 16);

	// The same on several QPs, each ACK covering part of its QP's requests
	for (int q = 2; q < 6; q++)
		for (int i = 0; i < 8; i++)
			request(q, 200 + i);
	for (int q = 2; q < 6; q++)
		upd.write(retransUpdate(q, 203, RC_ACK));
	step(2000);
	check("ACKs for the first half", 4 * 4);
	for (int q = 2; q < 6; q++)
		upd.write(retransUpdate(q, 207, RC_ACK));
	step(2000);
	check("ACKs for the rest", 4 * 4);

	// More inserts than the table holds, and an ACK for the first ones: the inserts stop on the empty
	// free list, the ACK goes through and frees entries, and the inserts go on
	const int over = META_TABLE_SIZE + 100;
	for (int i = 0; i < over; i++)
		request(7, 1000 + i);
	upd.write(retransUpdate(7, 1000 + 199, RC_ACK));
	step(40000);
	check("ACK with the table full", 200);
	upd.write(retransUpdate(7, 1000 + over - 1, RC_ACK));
	step(40000);
	check("ACK for the rest", over - 200);

	std::printf("%s\n", failures ? "FAILED" : "PASSED");
	return failures ? 1 : 0;
}
