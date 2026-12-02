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

#include "provizio/radar_api/radar_point_cloud.h"

#include <assert.h>
#include <math.h>
#include <string.h>

#include "provizio/radar_api/errno.h"
#include "provizio/util.h"

// deprecated structure used for backwards compatibility
#pragma pack(push, 1)
typedef struct provizio_radar_point_protocol_v1
{
    float x_meters;
    float y_meters;
    float z_meters;
    float radar_relative_radial_velocity_m_s;
    float signal_to_noise_ratio;
} provizio_radar_point_protocol_v1;
#pragma pack(pop)

static int provizio_network_floats_reversed(void)
{
    const float test_value = 1.0F;
    return ((const char *)(&test_value))[3] != 0;
}

void provizio_return_point_cloud(provizio_radar_point_cloud_api_context *context,
                                 provizio_radar_point_cloud *point_cloud)
{
    // First of all, make sure all older but incomplete point clouds have been already returned
#pragma unroll
    for (size_t i = 0; i < PROVIZIO__RADAR_POINT_CLOUD_API_CONTEXT_IMPL_POINT_CLOUDS_BEING_RECEIVED_COUNT; ++i)
    {
        provizio_radar_point_cloud *other_point_cloud = &context->impl.point_clouds_being_received[i];
        if (other_point_cloud != point_cloud && other_point_cloud->num_points_expected > 0 &&
            other_point_cloud->frame_index < point_cloud->frame_index)
        {
            // Make sure to return the obsolete point cloud first
            provizio_return_point_cloud(context, other_point_cloud);
        }
    }

    context->callback(point_cloud, context);
    memset(point_cloud, 0, sizeof(provizio_radar_point_cloud));
}

static int provizio_is_point_cloud_frame_index_restart(const provizio_radar_point_cloud_api_context *context,
                                                       const uint32_t frame_index, const uint64_t timestamp)
{
    // Expected to be called for frame_index <= context->impl.latest_frame only, i.e. for either a late (reordered)
    // packet of an older or the latest frame, or the first packet seen after the radar restarted its frame index.
    assert(frame_index <= context->impl.latest_frame);

    // Packets can't be reordered across that many frames (they would be of no use anyway, as such old frames have
    // already been returned). This also covers radars restarting their clock along with the frame index, as long as
    // it drops by more than the threshold.
    int restart =
        (context->impl.latest_frame - frame_index > PROVIZIO__RADAR_API_FRAME_INDEX_RESTART_THRESHOLD) ? 1 : 0;

    // Both frame indices and timestamps grow, so a late packet of an older frame can't be timestamped later than a
    // newer frame being received. If it is, the frame index has restarted, however few frames ago it happened.
    // Besides, all packets of a frame carry the same timestamp (of the frame capture), so a packet timestamped
    // differently from a frame being received with the same frame index belongs to another frame, i.e. one that
    // reuses the frame index after a restart (also when the radar's clock was reset with it). Merging them would mix
    // up two frames.
#pragma unroll
    for (size_t i = 0; i < PROVIZIO__RADAR_POINT_CLOUD_API_CONTEXT_IMPL_POINT_CLOUDS_BEING_RECEIVED_COUNT; ++i)
    {
        const provizio_radar_point_cloud *point_cloud = &context->impl.point_clouds_being_received[i];
        if (point_cloud->num_points_expected > 0 &&
            ((point_cloud->frame_index > frame_index && point_cloud->timestamp < timestamp) ||
             (point_cloud->frame_index == frame_index && point_cloud->timestamp != timestamp)))
        {
            restart = 1;
        }
    }

    return restart;
}

provizio_radar_point_cloud *provizio_get_point_cloud_being_received(
    provizio_radar_point_cloud_api_context *context, provizio_radar_point_cloud_packet_header *packet_header)
{
    const uint32_t small_frame_index_cap = 0x0000ffff;
    const uint32_t large_frame_index_threshold = 0xffff0000;

    provizio_radar_point_cloud *point_cloud = NULL;

    const uint16_t radar_position_id = provizio_get_protocol_field_uint16_t(&packet_header->radar_position_id);
    const uint32_t frame_index = provizio_get_protocol_field_uint32_t(&packet_header->frame_index);
    const uint16_t total_points_in_frame = provizio_get_protocol_field_uint16_t(&packet_header->total_points_in_frame);
    const uint16_t radar_range = provizio_get_protocol_field_uint16_t(&packet_header->radar_range);
    const uint64_t timestamp = provizio_get_protocol_field_uint64_t(&packet_header->timestamp);

    if (context->radar_position_id == provizio_radar_position_unknown)
    {
        provizio_radar_point_cloud_api_context_assign(context, radar_position_id);
    }
    else if (context->radar_position_id != radar_position_id)
    {
        return NULL;
    }

    if (frame_index < small_frame_index_cap && context->impl.latest_frame > large_frame_index_threshold)
    {
        // A very special case: frame indices seem to have exceeded the 0xffffffff and have been reset. Let's reset the
        // state of the API to avoid complicated state-related issues. It's only done for packets of the radar this
        // context is assigned to (so packets of other radars, which are skipped, can't reset it), and the context
        // stays assigned to it.
        provizio_warning(
            "provizio_get_point_cloud_being_received: frame indices overflow detected - resetting API state");
        provizio_radar_point_cloud_api_context_init(context->callback, context->user_data, context);
        provizio_radar_point_cloud_api_context_assign(context, radar_position_id);
    }

    if (frame_index <= context->impl.latest_frame &&
        provizio_is_point_cloud_frame_index_restart(context, frame_index, timestamp))
    {
        // Some radars restart their frame index (from 0) whenever they start or switch range mode. Point clouds still
        // being received from before the restart will never be completed, and otherwise they'd keep occupying the
        // slots, as only older frames can be evicted (i.e. all the following frames would be skipped until frame
        // indices catch up), or get later frames with the same frame_index merged into them. So, let's return them
        // now as incomplete, the same way obsolete incomplete point clouds are returned when evicted by newer ones,
        // rather than dropping them: the data they hold is valid, and they precede all frames following the restart.
        provizio_warning("provizio_get_point_cloud_being_received: frame index restart detected - returning any "
                         "incomplete point clouds received before it");

#pragma unroll
        for (size_t i = 0; i < PROVIZIO__RADAR_POINT_CLOUD_API_CONTEXT_IMPL_POINT_CLOUDS_BEING_RECEIVED_COUNT; ++i)
        {
            point_cloud = &context->impl.point_clouds_being_received[i];
            if (point_cloud->num_points_expected > 0)
            {
                // Also returns all older incomplete point clouds first, so the frame_index order is kept
                provizio_return_point_cloud(context, point_cloud);
            }
        }

        context->impl.latest_frame = frame_index;
    }

    if (context->impl.latest_frame < frame_index)
    {
        context->impl.latest_frame = frame_index;
    }

    // Look for a point cloud already being received
#pragma unroll
    for (size_t i = 0; i < PROVIZIO__RADAR_POINT_CLOUD_API_CONTEXT_IMPL_POINT_CLOUDS_BEING_RECEIVED_COUNT; ++i)
    {
        point_cloud = &context->impl.point_clouds_being_received[i];
        if (point_cloud->frame_index == frame_index && point_cloud->num_points_expected > 0)
        {
            if (point_cloud->num_points_expected != total_points_in_frame)
            {
                provizio_warning("provizio_get_point_cloud_being_received: num_points_expected mismatch across "
                                 "different packets of the same frame");
            }

            if (point_cloud->radar_range != radar_range)
            {
                provizio_warning("provizio_get_point_cloud_being_received: radar_range mismatch across different "
                                 "packets of the same frame");
            }

            return point_cloud;
        }
    }

    provizio_radar_point_cloud *result = NULL;

    // Look for an empty point cloud to be used
#pragma unroll
    for (size_t i = 0; i < PROVIZIO__RADAR_POINT_CLOUD_API_CONTEXT_IMPL_POINT_CLOUDS_BEING_RECEIVED_COUNT; ++i)
    {
        point_cloud = &context->impl.point_clouds_being_received[i];
        if (point_cloud->num_points_expected == 0)
        {
            result = point_cloud;
        }
    }

    // We have to drop (well, return incomplete) the oldest incomplete point cloud unless it's newer than packet_header
    if (!result)
    {
#pragma unroll
        for (size_t i = 0; i < PROVIZIO__RADAR_POINT_CLOUD_API_CONTEXT_IMPL_POINT_CLOUDS_BEING_RECEIVED_COUNT; ++i)
        {
            point_cloud = &context->impl.point_clouds_being_received[i];
            if (point_cloud->frame_index < frame_index && (!result || point_cloud->frame_index < result->frame_index))
            {
                result = point_cloud;
            }
        }

        if (result != NULL)
        {
            // Return the obsolete incomplete point cloud
            provizio_return_point_cloud(context, result);
        }
    }

    if (result != NULL)
    {
        // Initialize the point cloud
        result->frame_index = frame_index;
        result->timestamp = timestamp;
        result->radar_position_id = radar_position_id;
        result->num_points_expected = total_points_in_frame;
        result->radar_range = radar_range;
        assert(result->num_points_received == 0);
    }

    return result;
}

size_t provizio_radar_point_cloud_packet_size(const provizio_radar_point_cloud_packet_header *header)
{
    size_t result = 0;
    const uint16_t num_points = provizio_get_protocol_field_uint16_t(&header->num_points_in_packet);
    const uint16_t protocol_version = provizio_get_protocol_field_uint16_t(&header->protocol_header.protocol_version);

    if ((protocol_version == 1) &&
        num_points > (PROVIZIO__MAX_PAYLOAD_PER_UDP_PACKET_BYTES - sizeof(provizio_radar_point_cloud_packet_header)) /
                         sizeof(provizio_radar_point_protocol_v1))
    {
        provizio_warning("provizio_radar_point_cloud_packet_size: num_points_in_packet exceeds "
                         "maximum allowed points for version 1 of the protocol!");
    }
    else if ((protocol_version != 1) && (num_points > PROVIZIO__MAX_RADAR_POINTS_PER_UDP_PACKET))
    {
        provizio_warning("provizio_radar_point_cloud_packet_size: num_points_in_packet exceeds "
                         "PROVIZIO__MAX_RADAR_POINTS_PER_UDP_PACKET!");
    }
    else
    {
        result = sizeof(provizio_radar_point_cloud_packet_header) + (sizeof(provizio_radar_point) * num_points);
    }

    return result;
}

void provizio_radar_point_cloud_api_context_init(provizio_radar_point_cloud_callback callback, void *user_data,
                                                 provizio_radar_point_cloud_api_context *context)
{
    memset(context, 0, sizeof(provizio_radar_point_cloud_api_context));

    context->callback = callback;
    context->user_data = user_data;
    context->radar_position_id = provizio_radar_position_unknown;
}

void provizio_radar_point_cloud_api_contexts_init(provizio_radar_point_cloud_callback callback, void *user_data,
                                                  provizio_radar_point_cloud_api_context *contexts, size_t num_contexts)
{
#pragma unroll(5)
    for (size_t i = 0; i < num_contexts; ++i)
    {
        provizio_radar_point_cloud_api_context_init(callback, user_data, &contexts[i]);
    }
}

int32_t provizio_radar_point_cloud_api_context_assign(provizio_radar_point_cloud_api_context *context,
                                                      provizio_radar_position radar_position_id)
{
    if (radar_position_id == provizio_radar_position_unknown)
    {
        provizio_error(
            "provizio_radar_point_cloud_api_context_assign: can't assign to provizio_radar_position_unknown");
        return PROVIZIO_E_ARGUMENT;
    }

    if (context->radar_position_id == radar_position_id)
    {
        return 0;
    }

    if (context->radar_position_id == provizio_radar_position_unknown)
    {
        context->radar_position_id = radar_position_id;
        return 0;
    }

    provizio_error("provizio_radar_point_cloud_api_context_assign: already assigned");
    return PROVIZIO_E_NOT_SUPPORTED;
}

int32_t provizio_check_radar_point_cloud_packet(provizio_radar_point_cloud_packet *packet, size_t packet_size)
{
    if (packet_size < sizeof(provizio_radar_api_protocol_header))
    {
        provizio_error("provizio_check_radar_point_cloud_packet: insufficient packet_size");
        return PROVIZIO_E_PROTOCOL;
    }

    if (provizio_get_protocol_field_uint16_t(&packet->header.protocol_header.packet_type) !=
        PROVIZIO__RADAR_API_POINT_CLOUD_PACKET_TYPE)
    {
        provizio_error("provizio_check_radar_point_cloud_packet: unexpected packet_type");
        return PROVIZIO_E_PROTOCOL;
    }

    if (provizio_get_protocol_field_uint16_t(&packet->header.protocol_header.protocol_version) >
        PROVIZIO__RADAR_API_POINT_CLOUD_PROTOCOL_VERSION)
    {
        provizio_error("provizio_check_radar_point_cloud_packet: Incompatible protocol version");
        return PROVIZIO_E_PROTOCOL;
    }

    if (packet_size < sizeof(provizio_radar_point_cloud_packet_header))
    {
        provizio_error("provizio_check_radar_point_cloud_packet: insufficient packet_size");
        return PROVIZIO_E_PROTOCOL;
    }

    size_t expected_packet_size = provizio_radar_point_cloud_packet_size(&packet->header);
    if (expected_packet_size == 0)
    {
        provizio_error("provizio_check_radar_point_cloud_packet: incorrect num_points_in_packet");
        return PROVIZIO_E_PROTOCOL;
    }

    if (packet_size != expected_packet_size)
    {
        provizio_error("provizio_check_radar_point_cloud_packet: incorrect packet_size");
        return PROVIZIO_E_PROTOCOL;
    }

    if (provizio_get_protocol_field_uint16_t(&packet->header.radar_position_id) == provizio_radar_position_unknown)
    {
        provizio_error("provizio_check_radar_point_cloud_packet: the value of radar_position_id can't be "
                       "provizio_radar_position_unknown");
        return PROVIZIO_E_PROTOCOL;
    }

    return 0;
}

int32_t provizio_check_for_too_many_points(provizio_radar_point_cloud *cloud, const uint16_t num_points_in_packet)
{
    // Use uint32_t to avoid overflowing uint16_t
    if ((uint32_t)cloud->num_points_received + (uint32_t)num_points_in_packet > (uint32_t)cloud->num_points_expected)
    {
        provizio_error("provizio_handle_radar_point_cloud_packet_checked: Too many points received"
#ifndef PROVIZIO__AVOID_PACKETS_DUPLICATION
                       ", consider enabling AVOID_PACKETS_DUPLICATION option"
#endif
        );
        return PROVIZIO_E_PROTOCOL;
    }

    provizio_verbose("provizio_check_for_too_many_points: OK");
    return 0;
}

int32_t provizio_handle_radar_point_cloud_packet_checked(provizio_radar_point_cloud_api_context *context,
                                                         provizio_radar_point_cloud_packet *packet)
{
    provizio_radar_point_cloud *cloud = provizio_get_point_cloud_being_received(context, &packet->header);
    if (!cloud)
    {
        // Skip the packet (warning has already been published in get_point_cloud_being_received)
        return PROVIZIO_E_SKIPPED;
    }

    if (provizio_get_protocol_field_uint16_t(&packet->header.total_points_in_frame) == 0)
    {
        // No points in the frame - just skip it
        provizio_verbose("provizio_handle_radar_point_cloud_packet_checked: Empty frame");
        return PROVIZIO_E_SKIPPED;
    }

    const uint16_t num_points_in_packet = provizio_get_protocol_field_uint16_t(&packet->header.num_points_in_packet);
#ifndef PROVIZIO__AVOID_PACKETS_DUPLICATION
    {
        int32_t status = provizio_check_for_too_many_points(cloud, num_points_in_packet);
        if (status != 0)
        {
            return status;
        }
    }
    provizio_radar_point *output_to = &cloud->radar_points[cloud->num_points_received];
#else
    provizio_radar_point output_buffer[PROVIZIO__MAX_RADAR_POINTS_PER_UDP_PACKET_IN_ALL_PROTOCOL_VERSIONS];
    memset(output_buffer, 0, sizeof(output_buffer));
    provizio_radar_point *output_to = output_buffer;
#endif

    const uint16_t protocol_version =
        provizio_get_protocol_field_uint16_t(&packet->header.protocol_header.protocol_version);

#ifdef PROVIZIO__VERBOSE
    provizio_verbose("provizio_handle_radar_point_cloud_packet_checked: protocol_version = %d", (int)protocol_version);
#endif // PROVIZIO__VERBOSE

    // Append new points to the point cloud being received
    if (!provizio_network_floats_reversed() && (protocol_version >= 2))
    {
        // Optimized version: host machine uses network byte order for floats, no need to convert them
        // LCOV_EXCL_START: host CPU arch dependent
        memcpy(output_to, &packet->radar_points, sizeof(provizio_radar_point) * num_points_in_packet);
        // LCOV_EXCL_STOP
    }
    else
    {
        // LCOV_EXCL_START: host CPU arch dependent
        for (uint16_t i = 0; i < num_points_in_packet; ++i)
        {
            provizio_radar_point *out_point = output_to + i;
            provizio_radar_point *in_point = NULL;

            if (protocol_version >= 2)
            {
                in_point = &packet->radar_points[i];
            }
            else if (protocol_version == 1)
            {
                in_point = (provizio_radar_point *)&(((provizio_radar_point_protocol_v1 *)packet->radar_points)[i]);
            }
            else
            {
                provizio_error("provizio_handle_radar_point_cloud_packet_checked: invalid protocol version");
                return PROVIZIO_E_PROTOCOL;
            }

            out_point->x_meters = provizio_get_protocol_field_float(&in_point->x_meters);
            out_point->y_meters = provizio_get_protocol_field_float(&in_point->y_meters);
            out_point->z_meters = provizio_get_protocol_field_float(&in_point->z_meters);
            out_point->radar_relative_radial_velocity_m_s =
                provizio_get_protocol_field_float(&in_point->radar_relative_radial_velocity_m_s);
            out_point->signal_to_noise_ratio = provizio_get_protocol_field_float(&in_point->signal_to_noise_ratio);

            if (protocol_version >= 2)
            {
                out_point->ground_relative_radial_velocity_m_s =
                    provizio_get_protocol_field_float(&in_point->ground_relative_radial_velocity_m_s);
            }
            else
            {
                out_point->ground_relative_radial_velocity_m_s = nanf("");
            }
        }
        // LCOV_EXCL_STOP
    }

#ifdef PROVIZIO__AVOID_PACKETS_DUPLICATION
    for (uint16_t past_packet_start = 0; past_packet_start + num_points_in_packet <= cloud->num_points_received;
         ++past_packet_start)
    {
        provizio_radar_point *packet_in_cloud = &cloud->radar_points[past_packet_start];
        if (memcmp(packet_in_cloud, output_buffer, sizeof(provizio_radar_point) * num_points_in_packet) == 0)
        {
            // Drop the duplication
            provizio_verbose("provizio_handle_radar_point_cloud_packet_checked: Packet dropped as duplicated");
            return PROVIZIO_E_SKIPPED;
        }
    }

    {
        int32_t status = provizio_check_for_too_many_points(cloud, num_points_in_packet);
        if (status != 0)
        {
            return status;
        }
    }

    memcpy(&cloud->radar_points[cloud->num_points_received], output_to,
           sizeof(provizio_radar_point) * num_points_in_packet);
#endif

#ifdef PROVIZIO__VERBOSE
    for (uint16_t i = 0; i < num_points_in_packet; ++i)
    {
        provizio_radar_point *out_point = output_to + i;
        provizio_verbose(
            "provizio_handle_radar_point_cloud_packet_checked: Got point at frame #%d: {%f, %f, %f, %f, %f, %f}",
            (int)cloud->frame_index, out_point->x_meters, out_point->y_meters, out_point->z_meters,
            out_point->radar_relative_radial_velocity_m_s, out_point->ground_relative_radial_velocity_m_s,
            out_point->signal_to_noise_ratio);
    }
#endif // PROVIZIO__VERBOSE

    cloud->num_points_received += num_points_in_packet;

    if (cloud->num_points_received == cloud->num_points_expected)
    {
        provizio_verbose("provizio_handle_radar_point_cloud_packet_checked: Return complete point cloud");
        provizio_return_point_cloud(context, cloud);
    }
    else
    {
        provizio_verbose("provizio_handle_radar_point_cloud_packet_checked: Success, but incomplete yet");
    }

    return 0;
}

int32_t provizio_handle_radar_point_cloud_packet(provizio_radar_point_cloud_api_context *context,
                                                 provizio_radar_point_cloud_packet *packet, size_t packet_size)
{
    const int32_t check_status = provizio_check_radar_point_cloud_packet(packet, packet_size);
    if (check_status != 0)
    {
        provizio_verbose("provizio_handle_radar_point_cloud_packet: Packet check failed");
        return check_status;
    }

    return provizio_handle_radar_point_cloud_packet_checked(context, packet);
}

provizio_radar_point_cloud_api_context *provizio_get_radar_point_cloud_api_context_by_position_id(
    provizio_radar_point_cloud_api_context *contexts, size_t num_contexts, provizio_radar_point_cloud_packet *packet)
{
    const uint16_t radar_position_id = provizio_get_protocol_field_uint16_t(&packet->header.radar_position_id);
    assert(radar_position_id != provizio_radar_position_unknown);

#pragma unroll(5)
    for (size_t i = 0; i < num_contexts; ++i)
    {
        if (contexts[i].radar_position_id == radar_position_id)
        {
            // Found the correct context
            return &contexts[i];
        }
    }

    // There is no context for this radar_position_id yet, let's look for a yet unused context
#pragma unroll(5)
    for (size_t i = 0; i < num_contexts; ++i)
    {
        provizio_radar_point_cloud_api_context *context = &contexts[i];
        if (context->radar_position_id == provizio_radar_position_unknown)
        {
            // Found!
            return context;
        }
    }

    // Not found
    provizio_error("provizio_get_radar_point_cloud_api_context_by_position_id: Out of available contexts");
    return NULL;
}

int32_t provizio_handle_radars_point_cloud_packet(provizio_radar_point_cloud_api_context *contexts, size_t num_contexts,
                                                  provizio_radar_point_cloud_packet *packet, size_t packet_size)
{
    const int32_t check_status = provizio_check_radar_point_cloud_packet(packet, packet_size);
    if (check_status != 0)
    {
        provizio_verbose("provizio_handle_radars_point_cloud_packet: Packet check failed");
        return check_status;
    }

    provizio_radar_point_cloud_api_context *context =
        provizio_get_radar_point_cloud_api_context_by_position_id(contexts, num_contexts, packet);

    if (!context)
    {
        // Error message has been already posted by provizio_get_radar_point_cloud_api_context_by_position_id
        return PROVIZIO_E_OUT_OF_CONTEXTS;
    }

    return provizio_handle_radar_point_cloud_packet_checked(context, packet);
}

int32_t provizio_handle_possible_radar_point_cloud_packet(provizio_radar_point_cloud_api_context *context,
                                                          const void *payload, size_t payload_size)
{
    return provizio_handle_possible_radars_point_cloud_packet(context, 1, payload, payload_size);
}

int32_t provizio_handle_possible_radars_point_cloud_packet(provizio_radar_point_cloud_api_context *contexts,
                                                           size_t num_contexts, const void *payload,
                                                           size_t payload_size)
{
    if (payload_size < sizeof(provizio_radar_point_cloud_packet_header))
    {
        provizio_verbose("provizio_handle_possible_radars_point_cloud_packet: Not enough data");
        return PROVIZIO_E_SKIPPED;
    }

    provizio_radar_point_cloud_packet_header *packet_header = (provizio_radar_point_cloud_packet_header *)payload;
    if (provizio_get_protocol_field_uint16_t(&packet_header->protocol_header.packet_type) !=
        PROVIZIO__RADAR_API_POINT_CLOUD_PACKET_TYPE)
    {
        provizio_verbose("provizio_handle_possible_radars_point_cloud_packet: Non-point cloud packet");
        return PROVIZIO_E_SKIPPED;
    }

    if (provizio_get_protocol_field_uint16_t(&packet_header->protocol_header.protocol_version) >
        PROVIZIO__RADAR_API_POINT_CLOUD_PROTOCOL_VERSION)
    {
        provizio_error("provizio_handle_possible_radar_point_cloud_packet: Incompatible protocol version");
        return PROVIZIO_E_PROTOCOL;
    }

    return num_contexts != 1
               ? provizio_handle_radars_point_cloud_packet(contexts, num_contexts,
                                                           (provizio_radar_point_cloud_packet *)payload, payload_size)
               : provizio_handle_radar_point_cloud_packet(contexts, (provizio_radar_point_cloud_packet *)payload,
                                                          payload_size);
}
