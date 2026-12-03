// Copyright 2022 Provizio Ltd.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#ifndef PROVIZIO_RADAR_API_COMMON
#define PROVIZIO_RADAR_API_COMMON

#include "provizio/common.h"

// Values are used to identify packet types, can't change even on protocol updates
#define PROVIZIO__RADAR_API_POINT_CLOUD_PACKET_TYPE ((uint16_t)1)
#define PROVIZIO__RADAR_API_SET_RANGE_PACKET_TYPE ((uint16_t)2)
#define PROVIZIO__RADAR_API_SET_RANGE_ACKNOWLEDGEMENT_PACKET_TYPE ((uint16_t)3)
#define PROVIZIO__RADAR_API_SET_RANGE_RESPONSE_PACKET_TYPE ((uint16_t)4)
#define PROVIZIO__RADAR_API_ENTITIES_PACKET_TYPE ((uint16_t)5)

// Some radars restart their frame index (from 0) whenever they start or switch range mode. A packet whose frame index
// isn't above the latest one received is recognized as such a restart, rather than a late (reordered) packet, when
// either its timestamp is later than the one of a newer frame still being received, or it differs from the one of a
// frame with the same frame index still being received (all packets of a frame carry the same timestamp), or its frame
// index is lower than the latest one by more than PROVIZIO__RADAR_API_FRAME_INDEX_RESTART_THRESHOLD frames. The latter
// also covers radars whose clock is reset along with the frame index, as long as it drops by more than the threshold.
// Otherwise, the frames following such a restart can't be told apart from late packets, and may get skipped until
// their frame index reaches the one of a frame still being received. Conversely, a packet delayed by more than the
// threshold, or across a restart, is taken for a restart, so frames being received get returned incomplete. Can be
// overridden when building the library.
#ifndef PROVIZIO__RADAR_API_FRAME_INDEX_RESTART_THRESHOLD
#define PROVIZIO__RADAR_API_FRAME_INDEX_RESTART_THRESHOLD ((uint32_t)64)
#endif // PROVIZIO__RADAR_API_FRAME_INDEX_RESTART_THRESHOLD

// Use packed structs intended to be sent for binary compatibility across all CPUs
#pragma pack(push, 1)

/**
 * @brief 4-bytes header prefix used to identify a packet type and the protocol version
 *
 * @note This struct should never change, even on protocol updates
 * @see provizio_set_protocol_field_uint16_t
 * @see provizio_get_protocol_field_uint16_t
 */
typedef struct provizio_radar_api_protocol_header
{
    uint16_t packet_type;      // Identifies a protocol packet, one of PROVIZIO__*_PACKET_TYPE
    uint16_t protocol_version; // Packet type - specific protocol version, used for backward compatibility
} provizio_radar_api_protocol_header;

// Reset alignment settings
#pragma pack(pop)

#if defined(__cplusplus) && __cplusplus >= 201103L
static_assert(offsetof(provizio_radar_api_protocol_header, packet_type) == 0,
              "Unexpected position of protocol_header in provizio_radar_api_protocol_header");
static_assert(offsetof(provizio_radar_api_protocol_header, protocol_version) == 2,
              "Unexpected position of frame_index in provizio_radar_api_protocol_header");
static_assert(sizeof(provizio_radar_api_protocol_header) == 4, "Unexpected size of provizio_radar_api_protocol_header");
#endif // defined(__cplusplus) && __cplusplus >= 201103L

#endif // PROVIZIO_RADAR_API_COMMON
