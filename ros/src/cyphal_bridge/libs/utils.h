#pragma once

#include <stdint.h>

#include <cyphal/cyphal.h>

#include <uavcan/node/Heartbeat_1_0.h>

TYPE_ALIAS(HBeat, uavcan_node_Heartbeat_1_0)

uint64_t timeMillis();

#define EACH_N_TICKS(N, counter, code_blk) \
    if ((tick - (counter)) >= (N)) {        \
        (counter) = tick;                   \
        code_blk                            \
    }
