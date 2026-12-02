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

#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "unity/unity.h"

#include "provizio/radar_api/errno.h"
#include "provizio/radar_api/radar_point_cloud.h"
#include "provizio/socket.h"
#include "provizio/util.h"

#include "test_point_cloud_callbacks.h"

#pragma pack(push, 1)
typedef struct provizio_radar_point_protocol_v1
{
    float x_meters;                           // Forward, radar relative
    float y_meters;                           // Left, radar relative
    float z_meters;                           // Up, radar relative
    float radar_relative_radial_velocity_m_s; // Forward, radar relative
    float signal_to_noise_ratio;
} provizio_radar_point_protocol_v1;

#define PROVIZIO__MAX_RADAR_POINTS_PER_UDP_PACKET_PROTOCOL_V1 ((uint16_t)72)

typedef struct provizio_radar_point_cloud_packet_protocol_v1
{
    provizio_radar_point_cloud_packet_header header;
    provizio_radar_point_protocol_v1 radar_points[PROVIZIO__MAX_RADAR_POINTS_PER_UDP_PACKET_PROTOCOL_V1];
} provizio_radar_point_cloud_packet_protocol_v1;
#pragma pack(pop)

enum
{
    test_message_length = 1024
};
static char provizio_test_warning[test_message_length]; // NOLINT: non-const global by design
static char provizio_test_error[test_message_length];   // NOLINT: non-const global by design

static void test_provizio_on_warning(const char *warning)
{
    strncpy(provizio_test_warning, warning, test_message_length - 1);
}

static void test_provizio_on_error(const char *error)
{
    strncpy(provizio_test_error, error, test_message_length - 1);
}

void test_provizio_radar_point_cloud_callback(const provizio_radar_point_cloud *point_cloud,
                                              provizio_radar_point_cloud_api_context *context)
{
    test_provizio_radar_point_cloud_callback_data *data =
        (test_provizio_radar_point_cloud_callback_data *)context->user_data;

    ++data->called_times;

    // Shift last_point_clouds
    memmove(&data->last_point_clouds[1], &data->last_point_clouds[0],
            sizeof(provizio_radar_point_cloud) * (PROVIZIO__TEST_CALLBACK_DATA_NUM_POINT_CLOUDS - 1));

    // Update the most recent of last_point_clouds
    data->last_point_clouds[0] = *point_cloud;
}

static void fill_packet_points(provizio_radar_point_cloud_packet *packet, const uint16_t num_points_in_packet)
{
    const float x_meters_min = -100.0F;
    const float x_meters_max = 100.0F;
    const float x_meters_step = 12.33F;
    const float y_meters_min = -15.0F;
    const float y_meters_max = 15.0F;
    const float y_meters_step = 1.17F;
    const float z_meters_min = -2.0F;
    const float z_meters_max = 25.0F;
    const float z_meters_step = 0.47F;
    const float relative_velocity_min = -30.0F;
    const float relative_velocity_max = 30.0F;
    const float relative_velocity_step = 5.31F;
    const float ground_velocity_min = -3.0F;
    const float ground_velocity_max = 13.0F;
    const float ground_velocity_step = 3.14F;
    const float signal_to_noise_ratio_min = 2.0F;
    const float signal_to_noise_ratio_max = 50.0F;
    const float signal_to_noise_ratio_step = 3.73F;
    const float half = 0.5F;

    float x_meters = (x_meters_min + x_meters_max) * half;
    float y_meters = (y_meters_min + y_meters_max) * half;
    float z_meters = (z_meters_min + z_meters_max) * half;
    float relative_velocity = (relative_velocity_min + relative_velocity_max) * half;
    float ground_velocity = (ground_velocity_min + ground_velocity_max) * half;
    float signal_to_noise_ratio = (signal_to_noise_ratio_min + signal_to_noise_ratio_max) * half;

#pragma unroll(8)
    for (uint16_t j = 0; j < num_points_in_packet; ++j) // NOLINT: The loop is just fine
    {
#define PROVIZIO__NEXT_TEST_VALUE(v) ((v##_min) + fmodf((v) + (v##_step) - (v##_min), (v##_max) - (v##_min)))
        x_meters = PROVIZIO__NEXT_TEST_VALUE(x_meters);
        y_meters = PROVIZIO__NEXT_TEST_VALUE(y_meters);
        z_meters = PROVIZIO__NEXT_TEST_VALUE(z_meters);
        relative_velocity = PROVIZIO__NEXT_TEST_VALUE(relative_velocity);
        ground_velocity = PROVIZIO__NEXT_TEST_VALUE(ground_velocity);
        signal_to_noise_ratio = PROVIZIO__NEXT_TEST_VALUE(signal_to_noise_ratio);
#undef PROVIZIO__NEXT_TEST_VALUE

        provizio_set_protocol_field_float(&packet->radar_points[j].x_meters, x_meters);
        provizio_set_protocol_field_float(&packet->radar_points[j].y_meters, y_meters);
        provizio_set_protocol_field_float(&packet->radar_points[j].z_meters, z_meters);
        provizio_set_protocol_field_float(&packet->radar_points[j].radar_relative_radial_velocity_m_s,
                                          relative_velocity);
        provizio_set_protocol_field_float(&packet->radar_points[j].signal_to_noise_ratio, signal_to_noise_ratio);
        provizio_set_protocol_field_float(&packet->radar_points[j].ground_relative_radial_velocity_m_s,
                                          ground_velocity);
    }
}

static int32_t create_test_pointcloud_packet(provizio_radar_point_cloud_packet *packet, const uint32_t frame_index,
                                             const uint64_t timestamp, const uint16_t radar_position_id,
                                             const uint16_t radar_range, const uint16_t total_points_in_frame,
                                             const uint16_t num_points_in_packet)
{
    memset(packet, 0, sizeof(provizio_radar_point_cloud_packet));

    provizio_set_protocol_field_uint16_t(&packet->header.protocol_header.packet_type,
                                         PROVIZIO__RADAR_API_POINT_CLOUD_PACKET_TYPE);
    provizio_set_protocol_field_uint16_t(&packet->header.protocol_header.protocol_version,
                                         PROVIZIO__RADAR_API_POINT_CLOUD_PROTOCOL_VERSION);
    provizio_set_protocol_field_uint32_t(&packet->header.frame_index, frame_index);
    provizio_set_protocol_field_uint64_t(&packet->header.timestamp, timestamp);
    provizio_set_protocol_field_uint16_t(&packet->header.radar_position_id, radar_position_id);
    provizio_set_protocol_field_uint16_t(&packet->header.radar_range, radar_range);
    provizio_set_protocol_field_uint16_t(&packet->header.total_points_in_frame, total_points_in_frame);
    provizio_set_protocol_field_uint16_t(&packet->header.num_points_in_packet, num_points_in_packet);

    fill_packet_points(packet, num_points_in_packet);

    return 0;
}

static int32_t create_test_pointcloud_packet_v1(provizio_radar_point_cloud_packet_protocol_v1 *packet,
                                                const uint32_t frame_index, const uint64_t timestamp,
                                                const uint16_t radar_position_id, const uint16_t radar_range,
                                                const uint16_t total_points_in_frame,
                                                const uint16_t num_points_in_packet)
{
    const float x_meters_min = -100.0F;
    const float x_meters_max = 100.0F;
    const float x_meters_step = 12.33F;
    const float y_meters_min = -15.0F;
    const float y_meters_max = 15.0F;
    const float y_meters_step = 1.17F;
    const float z_meters_min = -2.0F;
    const float z_meters_max = 25.0F;
    const float z_meters_step = 0.47F;
    const float velocity_min = -30.0F;
    const float velocity_max = 30.0F;
    const float velocity_step = 5.31F;
    const float signal_to_noise_ratio_min = 2.0F;
    const float signal_to_noise_ratio_max = 50.0F;
    const float signal_to_noise_ratio_step = 3.73F;
    const float half = 0.5F;

    float x_meters = (x_meters_min + x_meters_max) * half;
    float y_meters = (y_meters_min + y_meters_max) * half;
    float z_meters = (z_meters_min + z_meters_max) * half;
    float velocity = (velocity_min + velocity_max) * half;
    float signal_to_noise_ratio = (signal_to_noise_ratio_min + signal_to_noise_ratio_max) * half;

    memset(packet, 0, sizeof(provizio_radar_point_cloud_packet_protocol_v1));

    provizio_set_protocol_field_uint16_t(&packet->header.protocol_header.packet_type,
                                         PROVIZIO__RADAR_API_POINT_CLOUD_PACKET_TYPE);
    provizio_set_protocol_field_uint16_t(&packet->header.protocol_header.protocol_version, 1);
    provizio_set_protocol_field_uint32_t(&packet->header.frame_index, frame_index);
    provizio_set_protocol_field_uint64_t(&packet->header.timestamp, timestamp);
    provizio_set_protocol_field_uint16_t(&packet->header.radar_position_id, radar_position_id);
    provizio_set_protocol_field_uint16_t(&packet->header.radar_range, radar_range);
    provizio_set_protocol_field_uint16_t(&packet->header.total_points_in_frame, total_points_in_frame);
    provizio_set_protocol_field_uint16_t(&packet->header.num_points_in_packet, num_points_in_packet);

#pragma unroll(8)
    for (uint16_t j = 0; j < num_points_in_packet; ++j) // NOLINT: The loop is just fine
    {
#define PROVIZIO__NEXT_TEST_VALUE(v) ((v##_min) + fmodf((v) + (v##_step) - (v##_min), (v##_max) - (v##_min)))
        x_meters = PROVIZIO__NEXT_TEST_VALUE(x_meters);
        y_meters = PROVIZIO__NEXT_TEST_VALUE(y_meters);
        z_meters = PROVIZIO__NEXT_TEST_VALUE(z_meters);
        velocity = PROVIZIO__NEXT_TEST_VALUE(velocity);
        signal_to_noise_ratio = PROVIZIO__NEXT_TEST_VALUE(signal_to_noise_ratio);
#undef PROVIZIO__NEXT_TEST_VALUE

        provizio_set_protocol_field_float(&packet->radar_points[j].x_meters, x_meters);
        provizio_set_protocol_field_float(&packet->radar_points[j].y_meters, y_meters);
        provizio_set_protocol_field_float(&packet->radar_points[j].z_meters, z_meters);
        provizio_set_protocol_field_float(&packet->radar_points[j].radar_relative_radial_velocity_m_s, velocity);
        provizio_set_protocol_field_float(&packet->radar_points[j].signal_to_noise_ratio, signal_to_noise_ratio);
    }

    return 0;
}

static void test_provizio_radar_point_cloud_packet_size(void)
{
    provizio_radar_point_cloud_packet_header header;
    memset(&header, 0, sizeof(header));

    provizio_set_protocol_field_uint16_t(&header.num_points_in_packet, 0);
    TEST_ASSERT_EQUAL_UINT64(sizeof(header), provizio_radar_point_cloud_packet_size(&header));

    provizio_set_protocol_field_uint16_t(&header.num_points_in_packet, 1);
    TEST_ASSERT_EQUAL_UINT64(sizeof(header) + sizeof(provizio_radar_point),
                             provizio_radar_point_cloud_packet_size(&header));

    provizio_set_protocol_field_uint16_t(&header.num_points_in_packet, 2);
    TEST_ASSERT_EQUAL_UINT64(sizeof(header) + (sizeof(provizio_radar_point) * 2),
                             provizio_radar_point_cloud_packet_size(&header));

    provizio_set_protocol_field_uint16_t(&header.num_points_in_packet, PROVIZIO__MAX_RADAR_POINTS_PER_UDP_PACKET);
    TEST_ASSERT_EQUAL_UINT64(sizeof(header) +
                                 (sizeof(provizio_radar_point) * PROVIZIO__MAX_RADAR_POINTS_PER_UDP_PACKET),
                             provizio_radar_point_cloud_packet_size(&header));

    provizio_set_on_warning(&test_provizio_on_warning);
    provizio_set_protocol_field_uint16_t(&header.num_points_in_packet, PROVIZIO__MAX_RADAR_POINTS_PER_UDP_PACKET + 1);
    TEST_ASSERT_EQUAL_UINT64(0, provizio_radar_point_cloud_packet_size(&header));
    TEST_ASSERT_EQUAL_STRING("provizio_radar_point_cloud_packet_size: num_points_in_packet exceeds "
                             "PROVIZIO__MAX_RADAR_POINTS_PER_UDP_PACKET!",
                             provizio_test_warning);
    provizio_set_on_warning(NULL);
}

static void test_provizio_check_radar_point_cloud_packet(void)
{
    const uint16_t num_points = 10;

    provizio_set_on_error(&test_provizio_on_error);

    test_provizio_radar_point_cloud_callback_data *callback_data =
        (test_provizio_radar_point_cloud_callback_data *)malloc(sizeof(test_provizio_radar_point_cloud_callback_data));
    memset(callback_data, 0, sizeof(test_provizio_radar_point_cloud_callback_data));

    provizio_radar_point_cloud_api_context api_context;
    provizio_radar_point_cloud_api_context_init(&test_provizio_radar_point_cloud_callback, callback_data, &api_context);

    provizio_radar_point_cloud_packet packet;
    memset(&packet, 0, sizeof(packet));
    fill_packet_points(&packet, num_points);

    // Check failure due to size < sizeof(provizio_radar_api_protocol_header)
    TEST_ASSERT_EQUAL_INT32(PROVIZIO_E_PROTOCOL,
                            provizio_handle_radar_point_cloud_packet(&api_context, &packet,
                                                                     sizeof(provizio_radar_api_protocol_header) - 1));
    TEST_ASSERT_EQUAL_STRING("provizio_check_radar_point_cloud_packet: insufficient packet_size", provizio_test_error);

    // Check incorrect packet type
    provizio_set_protocol_field_uint16_t(&packet.header.protocol_header.packet_type,
                                         PROVIZIO__RADAR_API_POINT_CLOUD_PACKET_TYPE + 1);
    TEST_ASSERT_EQUAL_INT32(PROVIZIO_E_PROTOCOL,
                            provizio_handle_radar_point_cloud_packet(&api_context, &packet, sizeof(packet)));
    TEST_ASSERT_EQUAL_STRING("provizio_check_radar_point_cloud_packet: unexpected packet_type", provizio_test_error);
    provizio_set_protocol_field_uint16_t(&packet.header.protocol_header.packet_type,
                                         PROVIZIO__RADAR_API_POINT_CLOUD_PACKET_TYPE);

    // Check incompatible protocol version
    provizio_set_protocol_field_uint16_t(&packet.header.protocol_header.protocol_version,
                                         PROVIZIO__RADAR_API_POINT_CLOUD_PROTOCOL_VERSION + 1);
    TEST_ASSERT_EQUAL_INT32(PROVIZIO_E_PROTOCOL,
                            provizio_handle_radar_point_cloud_packet(&api_context, &packet, sizeof(packet)));
    TEST_ASSERT_EQUAL_STRING("provizio_check_radar_point_cloud_packet: Incompatible protocol version",
                             provizio_test_error);
    provizio_set_protocol_field_uint16_t(&packet.header.protocol_header.protocol_version,
                                         PROVIZIO__RADAR_API_POINT_CLOUD_PROTOCOL_VERSION);

    // Check failure due to size < sizeof(provizio_radar_point_cloud_packet_header)
    TEST_ASSERT_EQUAL_INT32(PROVIZIO_E_PROTOCOL,
                            provizio_handle_radar_point_cloud_packet(
                                &api_context, &packet, sizeof(provizio_radar_point_cloud_packet_header) - 1));
    TEST_ASSERT_EQUAL_STRING("provizio_check_radar_point_cloud_packet: insufficient packet_size", provizio_test_error);

    // Check too many points in a packet
    provizio_set_protocol_field_uint16_t(&packet.header.protocol_header.protocol_version, 1);
    provizio_set_protocol_field_uint16_t(&packet.header.num_points_in_packet,
                                         PROVIZIO__MAX_RADAR_POINTS_PER_UDP_PACKET_IN_ALL_PROTOCOL_VERSIONS + 1);
    TEST_ASSERT_EQUAL_INT32(PROVIZIO_E_PROTOCOL,
                            provizio_handle_radar_point_cloud_packet(&api_context, &packet, sizeof(packet)));
    TEST_ASSERT_EQUAL_STRING("provizio_check_radar_point_cloud_packet: incorrect num_points_in_packet",
                             provizio_test_error);
    provizio_set_protocol_field_uint16_t(&packet.header.protocol_header.protocol_version,
                                         PROVIZIO__RADAR_API_POINT_CLOUD_PROTOCOL_VERSION);
    TEST_ASSERT_EQUAL_INT32(PROVIZIO_E_PROTOCOL,
                            provizio_handle_radar_point_cloud_packet(&api_context, &packet, sizeof(packet)));
    TEST_ASSERT_EQUAL_STRING("provizio_check_radar_point_cloud_packet: incorrect num_points_in_packet",
                             provizio_test_error);
    provizio_set_protocol_field_uint16_t(&packet.header.num_points_in_packet, num_points);

    // Check size mismatch as specified and as estimated by header (i.e. number of points in packet)
    TEST_ASSERT_EQUAL_INT32(
        PROVIZIO_E_PROTOCOL,
        provizio_handle_radar_point_cloud_packet(
            &api_context, &packet, provizio_radar_point_cloud_packet_size(&packet.header) - 1)); // 1 byte less
    TEST_ASSERT_EQUAL_STRING("provizio_check_radar_point_cloud_packet: incorrect packet_size", provizio_test_error);
    TEST_ASSERT_EQUAL_INT32(
        PROVIZIO_E_PROTOCOL,
        provizio_handle_radar_point_cloud_packet(
            &api_context, &packet, provizio_radar_point_cloud_packet_size(&packet.header) + 1)); // 1 byte more
    TEST_ASSERT_EQUAL_STRING("provizio_check_radar_point_cloud_packet: incorrect packet_size", provizio_test_error);

    // Check fails on radar_position_id = provizio_radar_position_unknown
    provizio_set_protocol_field_uint16_t(&packet.header.radar_position_id, provizio_radar_position_unknown);
    TEST_ASSERT_EQUAL_INT32(PROVIZIO_E_PROTOCOL,
                            provizio_handle_radar_point_cloud_packet(
                                &api_context, &packet, provizio_radar_point_cloud_packet_size(&packet.header)));
    TEST_ASSERT_EQUAL_STRING("provizio_check_radar_point_cloud_packet: the value of radar_position_id can't be "
                             "provizio_radar_position_unknown",
                             provizio_test_error);

    // Empty frame
    provizio_set_protocol_field_uint16_t(&packet.header.radar_position_id, provizio_radar_position_front_center);
    provizio_set_protocol_field_uint16_t(&packet.header.total_points_in_frame, 0);
    TEST_ASSERT_EQUAL_INT32(PROVIZIO_E_SKIPPED,
                            provizio_handle_radar_point_cloud_packet(
                                &api_context, &packet, provizio_radar_point_cloud_packet_size(&packet.header)));

    // All checks pass
    provizio_set_protocol_field_uint16_t(&packet.header.radar_position_id, provizio_radar_position_front_center);
    provizio_set_protocol_field_uint16_t(&packet.header.total_points_in_frame, num_points);
    TEST_ASSERT_EQUAL_INT32(0, provizio_handle_radar_point_cloud_packet(
                                   &api_context, &packet, provizio_radar_point_cloud_packet_size(&packet.header)));

    free(callback_data);

    provizio_set_on_error(NULL);
}

static void test_provizio_handle_radar_point_cloud_packet_warnings(void)
{
    const uint32_t frame_index = 1;
    const uint64_t timestamp = 2;
    const uint16_t radar_position_id = provizio_radar_position_front_center;
    const uint16_t num_points = 4;
    const float x_in_2 = 2.0F;
    const float x_in_3 = 3.0F;

    provizio_radar_point_cloud_api_context api_context;
    provizio_radar_point_cloud_api_context_init(NULL, NULL, &api_context);

    provizio_radar_point_cloud_packet packet;
    memset(&packet, 0, sizeof(packet));
    provizio_set_protocol_field_uint16_t(&packet.header.protocol_header.packet_type,
                                         PROVIZIO__RADAR_API_POINT_CLOUD_PACKET_TYPE);
    provizio_set_protocol_field_uint16_t(&packet.header.protocol_header.protocol_version,
                                         PROVIZIO__RADAR_API_POINT_CLOUD_PROTOCOL_VERSION);
    provizio_set_protocol_field_uint32_t(&packet.header.frame_index, frame_index);
    provizio_set_protocol_field_uint64_t(&packet.header.timestamp, timestamp);
    provizio_set_protocol_field_uint16_t(&packet.header.radar_position_id, radar_position_id);
    provizio_set_protocol_field_uint16_t(&packet.header.total_points_in_frame, num_points);
    provizio_set_protocol_field_uint16_t(&packet.header.num_points_in_packet, 1);
    provizio_set_protocol_field_uint16_t(&packet.header.radar_range, provizio_radar_range_medium);
    fill_packet_points(&packet, num_points);

    // Send first point
    TEST_ASSERT_EQUAL_INT32(0, provizio_handle_radar_point_cloud_packet(
                                   &api_context, &packet, provizio_radar_point_cloud_packet_size(&packet.header)));

    provizio_set_on_warning(&test_provizio_on_warning);

    // num_points_expected mismatch
    provizio_set_protocol_field_uint16_t(&packet.header.total_points_in_frame, num_points + 1);
    provizio_set_protocol_field_float(&packet.radar_points[0].x_meters, x_in_2); // So it's not a duplication
    TEST_ASSERT_EQUAL_INT32(0, provizio_handle_radar_point_cloud_packet(
                                   &api_context, &packet, provizio_radar_point_cloud_packet_size(&packet.header)));
    TEST_ASSERT_EQUAL_STRING("provizio_get_point_cloud_being_received: num_points_expected mismatch across different "
                             "packets of the same frame",
                             provizio_test_warning);
    provizio_set_protocol_field_uint16_t(&packet.header.total_points_in_frame, num_points);

    // radar_range mismatch
    provizio_set_protocol_field_uint16_t(&packet.header.radar_range, provizio_radar_range_ultra_long);
    provizio_set_protocol_field_float(&packet.radar_points[0].x_meters, x_in_3); // So it's not a duplication
    TEST_ASSERT_EQUAL_INT32(0, provizio_handle_radar_point_cloud_packet(
                                   &api_context, &packet, provizio_radar_point_cloud_packet_size(&packet.header)));
    TEST_ASSERT_EQUAL_STRING(
        "provizio_get_point_cloud_being_received: radar_range mismatch across different packets of the same frame",
        provizio_test_warning);

    provizio_set_on_warning(NULL);
}

static void test_provizio_handle_radars_point_cloud_packet_bad_packet(void)
{
    provizio_radar_point_cloud_packet bad_packet;
    memset(&bad_packet, 0, sizeof(bad_packet));

    provizio_set_on_error(&test_provizio_on_error);
    TEST_ASSERT_EQUAL_INT32(PROVIZIO_E_PROTOCOL,
                            provizio_handle_radars_point_cloud_packet(
                                NULL, 0, &bad_packet, sizeof(bad_packet.header.protocol_header) - 1)); // Size too small
    TEST_ASSERT_EQUAL_STRING("provizio_check_radar_point_cloud_packet: insufficient packet_size", provizio_test_error);
    provizio_set_on_error(NULL);
}

static void test_provizio_radar_point_cloud_api_context_assign(void)
{
    const uint32_t frame_index = 17;
    const uint64_t timestamp = 0x0123456789abcdef;
    const uint16_t radar_position_id = provizio_radar_position_front_left;
    const uint16_t num_points = 20;

    provizio_radar_point_cloud_api_context api_context;
    provizio_radar_point_cloud_api_context_init(NULL, NULL, &api_context);

    TEST_ASSERT_EQUAL_INT32(0, provizio_radar_point_cloud_api_context_assign(&api_context, radar_position_id));

    provizio_radar_point_cloud_packet packet;
    memset(&packet, 0, sizeof(packet));

    provizio_set_protocol_field_uint16_t(&packet.header.protocol_header.packet_type,
                                         PROVIZIO__RADAR_API_POINT_CLOUD_PACKET_TYPE);
    provizio_set_protocol_field_uint16_t(&packet.header.protocol_header.protocol_version,
                                         PROVIZIO__RADAR_API_POINT_CLOUD_PROTOCOL_VERSION);
    provizio_set_protocol_field_uint32_t(&packet.header.frame_index, frame_index);
    provizio_set_protocol_field_uint64_t(&packet.header.timestamp, timestamp);
    provizio_set_protocol_field_uint16_t(&packet.header.total_points_in_frame, num_points);
    provizio_set_protocol_field_uint16_t(&packet.header.num_points_in_packet, num_points - 1);

    // Expected radar position
    provizio_set_protocol_field_uint16_t(&packet.header.radar_position_id, radar_position_id);
    TEST_ASSERT_EQUAL_INT32(0, provizio_handle_radar_point_cloud_packet(
                                   &api_context, &packet, provizio_radar_point_cloud_packet_size(&packet.header)));

    // Unexpected radar position
    provizio_set_protocol_field_uint16_t(&packet.header.radar_position_id, radar_position_id + 1);
    TEST_ASSERT_EQUAL_INT32(PROVIZIO_E_SKIPPED,
                            provizio_handle_radar_point_cloud_packet(
                                &api_context, &packet, provizio_radar_point_cloud_packet_size(&packet.header)));

    // Reassign to the same position - OK
    TEST_ASSERT_EQUAL_INT32(0, provizio_radar_point_cloud_api_context_assign(&api_context, radar_position_id));

    // Reassign to another position once assigned - Fails
    provizio_set_on_error(&test_provizio_on_error);
    TEST_ASSERT_EQUAL_INT32(PROVIZIO_E_NOT_SUPPORTED,
                            provizio_radar_point_cloud_api_context_assign(&api_context, radar_position_id + 1));
    TEST_ASSERT_EQUAL_STRING("provizio_radar_point_cloud_api_context_assign: already assigned", provizio_test_error);
    provizio_set_on_error(NULL);

    // Unassign - Fails
    provizio_set_on_error(&test_provizio_on_error);
    TEST_ASSERT_EQUAL_INT32(PROVIZIO_E_ARGUMENT, provizio_radar_point_cloud_api_context_assign(
                                                     &api_context, provizio_radar_position_unknown));
    TEST_ASSERT_EQUAL_STRING(
        "provizio_radar_point_cloud_api_context_assign: can't assign to provizio_radar_position_unknown",
        provizio_test_error);
    provizio_set_on_error(NULL);
}

static void test_provizio_handle_possible_radar_point_cloud_packet_wrong_packet_size(void)
{
    provizio_radar_point_cloud_packet bad_packet;
    memset(&bad_packet, 0, sizeof(bad_packet));

    TEST_ASSERT_EQUAL_INT32(PROVIZIO_E_SKIPPED,
                            provizio_handle_possible_radar_point_cloud_packet(
                                NULL, &bad_packet, sizeof(provizio_radar_point_cloud_packet_header) - 1));
}

static void test_provizio_handle_possible_radar_point_cloud_packet_wrong_packet_type(void)
{
    provizio_radar_point_cloud_packet bad_packet;
    memset(&bad_packet, 0, sizeof(bad_packet));

    provizio_set_protocol_field_uint16_t(&bad_packet.header.protocol_header.packet_type,
                                         PROVIZIO__RADAR_API_POINT_CLOUD_PACKET_TYPE + 1);

    TEST_ASSERT_EQUAL_INT32(PROVIZIO_E_SKIPPED,
                            provizio_handle_possible_radar_point_cloud_packet(NULL, &bad_packet, sizeof(bad_packet)));
}

static void test_provizio_handle_possible_radar_point_cloud_packet_wrong_protocol_version(void)
{
    provizio_radar_point_cloud_packet bad_packet;
    memset(&bad_packet, 0, sizeof(bad_packet));

    provizio_set_protocol_field_uint16_t(&bad_packet.header.protocol_header.packet_type,
                                         PROVIZIO__RADAR_API_POINT_CLOUD_PACKET_TYPE);
    provizio_set_protocol_field_uint16_t(&bad_packet.header.protocol_header.protocol_version,
                                         PROVIZIO__RADAR_API_POINT_CLOUD_PROTOCOL_VERSION + 1);

    TEST_ASSERT_EQUAL_INT32(PROVIZIO_E_PROTOCOL,
                            provizio_handle_possible_radar_point_cloud_packet(NULL, &bad_packet, sizeof(bad_packet)));
}

static void test_provizio_handle_possible_radar_point_cloud_packet_ok(void)
{
    const uint32_t frame_index = 1000;
    const uint64_t timestamp = 0x0123456789abcdef;
    const uint16_t radar_position_id = provizio_radar_position_rear_left;
    const uint16_t num_points = 11;
    const uint16_t points_in_packet = 10;

    provizio_radar_point_cloud_packet packet;
    memset(&packet, 0, sizeof(packet));

    provizio_set_protocol_field_uint16_t(&packet.header.protocol_header.packet_type,
                                         PROVIZIO__RADAR_API_POINT_CLOUD_PACKET_TYPE);
    provizio_set_protocol_field_uint16_t(&packet.header.protocol_header.protocol_version,
                                         PROVIZIO__RADAR_API_POINT_CLOUD_PROTOCOL_VERSION);
    provizio_set_protocol_field_uint32_t(&packet.header.frame_index, frame_index);
    provizio_set_protocol_field_uint64_t(&packet.header.timestamp, timestamp);
    provizio_set_protocol_field_uint16_t(&packet.header.radar_position_id, radar_position_id);
    provizio_set_protocol_field_uint16_t(&packet.header.total_points_in_frame, num_points);
    provizio_set_protocol_field_uint16_t(&packet.header.num_points_in_packet, points_in_packet);

    provizio_radar_point_cloud_api_context api_context;
    provizio_radar_point_cloud_api_context_init(NULL, NULL, &api_context);

    TEST_ASSERT_EQUAL_INT32(0, provizio_handle_possible_radar_point_cloud_packet(
                                   &api_context, &packet, provizio_radar_point_cloud_packet_size(&packet.header)));
}

static void test_provizio_handle_possible_radars_point_cloud_packet_ok(void)
{
    const uint32_t frame_index = 1000;
    const uint64_t timestamp = 0x0123456789abcdef;
    const uint16_t radar_position_ids[2] = {provizio_radar_position_rear_left, provizio_radar_position_rear_right};
    const uint16_t num_points = 11;
    const uint16_t points_in_packet = 10;

    const size_t num_contexts = 2;
    provizio_radar_point_cloud_api_context *api_contexts =
        (provizio_radar_point_cloud_api_context *)malloc(sizeof(provizio_radar_point_cloud_api_context) * num_contexts);
    TEST_ASSERT_NOT_EQUAL(NULL, api_contexts);
    provizio_radar_point_cloud_api_contexts_init(NULL, NULL, api_contexts, num_contexts);

    for (size_t i = 0; i < num_contexts; ++i) // NOLINT: Don't unroll the loop
    {
        provizio_radar_point_cloud_packet packet;
        memset(&packet, 0, sizeof(packet));

        provizio_set_protocol_field_uint16_t(&packet.header.protocol_header.packet_type,
                                             PROVIZIO__RADAR_API_POINT_CLOUD_PACKET_TYPE);
        provizio_set_protocol_field_uint16_t(&packet.header.protocol_header.protocol_version,
                                             PROVIZIO__RADAR_API_POINT_CLOUD_PROTOCOL_VERSION);
        provizio_set_protocol_field_uint32_t(&packet.header.frame_index, frame_index);
        provizio_set_protocol_field_uint64_t(&packet.header.timestamp, timestamp);
        provizio_set_protocol_field_uint16_t(&packet.header.radar_position_id, radar_position_ids[i]);
        provizio_set_protocol_field_uint16_t(&packet.header.total_points_in_frame, num_points);
        provizio_set_protocol_field_uint16_t(&packet.header.num_points_in_packet, points_in_packet);

        TEST_ASSERT_EQUAL_INT32(
            0, provizio_handle_possible_radars_point_cloud_packet(
                   api_contexts, num_contexts, &packet, provizio_radar_point_cloud_packet_size(&packet.header)));
    }
    free(api_contexts);
}

static void test_provizio_handle_possible_radars_point_cloud_packet_ground_velocity(void)
{
    const uint32_t frame_index = 1000;
    const uint64_t timestamp = 0x0123456789abcdef;
    const uint16_t radar_position_ids[2] = {provizio_radar_position_rear_left, provizio_radar_position_rear_right};
    const uint16_t radar_ranges[2] = {provizio_radar_range_long, provizio_radar_range_medium};
    const uint16_t total_points = 10;
    const uint16_t points_in_packet = 10;

    const size_t num_contexts = 2;
    provizio_radar_point_cloud_api_context *api_contexts =
        (provizio_radar_point_cloud_api_context *)malloc(sizeof(provizio_radar_point_cloud_api_context) * num_contexts);
    TEST_ASSERT_NOT_EQUAL(NULL, api_contexts);

    test_provizio_radar_point_cloud_callback_data *callback_data =
        (test_provizio_radar_point_cloud_callback_data *)malloc(sizeof(test_provizio_radar_point_cloud_callback_data));
    TEST_ASSERT_NOT_EQUAL(NULL, callback_data);
    memset(callback_data, 0, sizeof(test_provizio_radar_point_cloud_callback_data));

    provizio_radar_point_cloud_api_contexts_init(&test_provizio_radar_point_cloud_callback, callback_data, api_contexts,
                                                 num_contexts);

    for (size_t i = 0; i < num_contexts; ++i) // NOLINT: Don't unroll the loop
    {
        provizio_radar_point_cloud_packet packet;
        memset(&packet, 0, sizeof(packet));

        TEST_ASSERT_EQUAL_INT32(0, // NOLINT
                                create_test_pointcloud_packet(&packet, frame_index, timestamp, radar_position_ids[i],
                                                              radar_ranges[i], total_points, points_in_packet));

        TEST_ASSERT_EQUAL_INT32(
            0, // NOLINT
            provizio_handle_possible_radars_point_cloud_packet(api_contexts, num_contexts, &packet,
                                                               provizio_radar_point_cloud_packet_size(&packet.header)));

        TEST_ASSERT_EQUAL_FLOAT( // NOLINT
            8.14,                // NOLINT
            callback_data->last_point_clouds[0].radar_points[0].ground_relative_radial_velocity_m_s);
    }

    free(api_contexts);
    free(callback_data);
}

static void test_provizio_check_radar_point_cloud_packet_v1(void)
{
    TEST_ASSERT_EQUAL_INT32(0, offsetof(provizio_radar_point_cloud_packet_protocol_v1, header));
    TEST_ASSERT_EQUAL_INT32(24, offsetof(provizio_radar_point_cloud_packet_protocol_v1, radar_points));
    TEST_ASSERT_EQUAL_INT32(1464, sizeof(provizio_radar_point_cloud_packet_protocol_v1));
    TEST_ASSERT_EQUAL_INT32(0, offsetof(provizio_radar_point_protocol_v1, x_meters));
    TEST_ASSERT_EQUAL_INT32(4, offsetof(provizio_radar_point_protocol_v1, y_meters));
    TEST_ASSERT_EQUAL_INT32(8, offsetof(provizio_radar_point_protocol_v1, z_meters));
    TEST_ASSERT_EQUAL_INT32(12, offsetof(provizio_radar_point_protocol_v1, radar_relative_radial_velocity_m_s));
    TEST_ASSERT_EQUAL_INT32(16, offsetof(provizio_radar_point_protocol_v1, signal_to_noise_ratio));
    TEST_ASSERT_EQUAL_INT32(20, sizeof(provizio_radar_point_protocol_v1));
}

static void test_provizio_handle_possible_radars_point_cloud_packet_v1(void)
{
    const uint32_t frame_index = 1000;
    const uint64_t timestamp = 0x0123456789abcdef;
    const uint16_t radar_position_ids[2] = {provizio_radar_position_rear_left, provizio_radar_position_rear_right};
    const uint16_t radar_ranges[2] = {provizio_radar_range_long, provizio_radar_range_medium};
    const uint16_t points_in_packet = 72;
    const uint16_t total_points = 72;

    const size_t num_contexts = 2;
    provizio_radar_point_cloud_api_context *api_contexts =
        (provizio_radar_point_cloud_api_context *)malloc(sizeof(provizio_radar_point_cloud_api_context) * num_contexts);
    TEST_ASSERT_NOT_EQUAL(NULL, api_contexts);

    test_provizio_radar_point_cloud_callback_data *callback_data =
        (test_provizio_radar_point_cloud_callback_data *)malloc(sizeof(test_provizio_radar_point_cloud_callback_data));
    TEST_ASSERT_NOT_EQUAL(NULL, callback_data);
    memset(callback_data, 0, sizeof(test_provizio_radar_point_cloud_callback_data));

    provizio_radar_point_cloud_api_contexts_init(&test_provizio_radar_point_cloud_callback, callback_data, api_contexts,
                                                 num_contexts);

    for (size_t i = 0; i < num_contexts; ++i) // NOLINT: Don't unroll the loop
    {
        provizio_radar_point_cloud_packet_protocol_v1 packet;
        memset(&packet, 0, sizeof(packet));

        TEST_ASSERT_EQUAL_INT32(0, // NOLINT
                                create_test_pointcloud_packet_v1(&packet, frame_index, timestamp, radar_position_ids[i],
                                                                 radar_ranges[i], total_points, points_in_packet));

        TEST_ASSERT_EQUAL_INT32( // NOLINT
            0, provizio_handle_possible_radars_point_cloud_packet(
                   api_contexts, num_contexts, &packet, provizio_radar_point_cloud_packet_size(&packet.header)));

        for (size_t j = 0; j < total_points; ++j)
        {
            TEST_ASSERT_EQUAL_FLOAT( // NOLINT
                nanf(""), callback_data->last_point_clouds[0].radar_points[j].ground_relative_radial_velocity_m_s);
        }

        // test greater than max allowed radar points in udp packet for protocol version 1 (code coverage)
        packet.header.frame_index += 1;
        packet.header.num_points_in_packet += 1;

        TEST_ASSERT_EQUAL_INT32( // NOLINT
            PROVIZIO_E_SKIPPED,
            provizio_handle_possible_radars_point_cloud_packet(api_contexts, num_contexts, &packet,
                                                               provizio_radar_point_cloud_packet_size(&packet.header)));
    }

    free(api_contexts);
    free(callback_data);
}

// Frame index restart tests
static const uint64_t provizio_test_restart_base_timestamp = 1700000000000000000ULL; // Nanoseconds since Unix Epoch
static const uint64_t provizio_test_restart_frame_period = 50000000ULL;              // 50ms
static const uint16_t provizio_test_restart_radar_position_id = provizio_radar_position_front_center;
static const uint16_t provizio_test_restart_total_points = 120;
static const uint16_t provizio_test_restart_points_in_packet = 60;
static const uint16_t provizio_test_restart_points_in_small_frame = 10;
static const float provizio_test_restart_marker_base = 1000.0F;

static const char *const provizio_test_restart_warning =
    "provizio_get_point_cloud_being_received: frame index restart detected - returning any incomplete point clouds "
    "received before it";

// Timestamp of a frame captured frame_number frames after the test started
static uint64_t test_restart_timestamp(const uint32_t frame_number)
{
    return provizio_test_restart_base_timestamp + ((uint64_t)frame_number * provizio_test_restart_frame_period);
}

// Handles a single point cloud packet, made unique (by its first point) so it's never dropped as duplicated
static int32_t test_restart_handle_packet(provizio_radar_point_cloud_api_context *api_context,
                                          const uint32_t frame_index, const uint64_t timestamp,
                                          const uint16_t total_points_in_frame, const uint16_t num_points_in_packet,
                                          const uint32_t packet_number)
{
    provizio_radar_point_cloud_packet packet;
    create_test_pointcloud_packet(&packet, frame_index, timestamp, provizio_test_restart_radar_position_id,
                                  provizio_radar_range_medium, total_points_in_frame, num_points_in_packet);
    provizio_set_protocol_field_float(&packet.radar_points[0].x_meters,
                                      provizio_test_restart_marker_base + (float)packet_number);

    return provizio_handle_radar_point_cloud_packet(api_context, &packet,
                                                    provizio_radar_point_cloud_packet_size(&packet.header));
}

// Handles the first half of a 2-packets frame, i.e. as if the second packet got lost
static int32_t test_restart_handle_half_frame(provizio_radar_point_cloud_api_context *api_context,
                                              const uint32_t frame_index, const uint64_t timestamp,
                                              const uint32_t packet_number)
{
    return test_restart_handle_packet(api_context, frame_index, timestamp, provizio_test_restart_total_points,
                                      provizio_test_restart_points_in_packet, packet_number);
}

// Handles a complete single-packet frame
static int32_t test_restart_handle_small_frame(provizio_radar_point_cloud_api_context *api_context,
                                               const uint32_t frame_index, const uint64_t timestamp,
                                               const uint32_t packet_number)
{
    return test_restart_handle_packet(api_context, frame_index, timestamp, provizio_test_restart_points_in_small_frame,
                                      provizio_test_restart_points_in_small_frame, packet_number);
}

static void test_restart_assert_point_cloud(const provizio_radar_point_cloud *point_cloud, const uint32_t frame_index,
                                            const uint64_t timestamp, const uint16_t num_points_expected,
                                            const uint16_t num_points_received)
{
    TEST_ASSERT_EQUAL_UINT32(frame_index, point_cloud->frame_index);
    TEST_ASSERT_EQUAL_UINT64(timestamp, point_cloud->timestamp);
    TEST_ASSERT_EQUAL_UINT16(num_points_expected, point_cloud->num_points_expected);
    TEST_ASSERT_EQUAL_UINT16(num_points_received, point_cloud->num_points_received);
}

static test_provizio_radar_point_cloud_callback_data *test_restart_init(
    provizio_radar_point_cloud_api_context *api_context)
{
    test_provizio_radar_point_cloud_callback_data *callback_data =
        (test_provizio_radar_point_cloud_callback_data *)malloc(sizeof(test_provizio_radar_point_cloud_callback_data));
    TEST_ASSERT_NOT_EQUAL(NULL, callback_data);
    memset(callback_data, 0, sizeof(test_provizio_radar_point_cloud_callback_data));
    provizio_radar_point_cloud_api_context_init(&test_provizio_radar_point_cloud_callback, callback_data, api_context);

    provizio_set_on_warning(&test_provizio_on_warning);
    provizio_test_warning[0] = '\0';

    return callback_data;
}

static void test_restart_finish(test_provizio_radar_point_cloud_callback_data *callback_data)
{
    provizio_set_on_warning(NULL);
    free(callback_data);
}

static void test_provizio_handle_radar_point_cloud_packet_frame_index_restart_two_incomplete(void)
{
    // A radar has been running for a while, and a packet of each of its last 2 frames got lost. Then it restarts its
    // frame index (e.g. on switching range mode).
    const uint32_t last_frames_before_restart[2] = {5000, 5001};
    const uint32_t num_frames_after_restart = 50;

    provizio_radar_point_cloud_api_context api_context;
    test_provizio_radar_point_cloud_callback_data *callback_data = test_restart_init(&api_context);

    uint32_t frame_number = 0;
    for (size_t i = 0; i < 2; ++i)
    {
        TEST_ASSERT_EQUAL_INT32(0, test_restart_handle_half_frame(&api_context, last_frames_before_restart[i],
                                                                  test_restart_timestamp(frame_number), frame_number));
        ++frame_number;
    }
    TEST_ASSERT_EQUAL_INT32(0, callback_data->called_times);
    TEST_ASSERT_EQUAL_STRING("", provizio_test_warning);

    // The first frame after the restart: both incomplete point clouds get returned, older first, followed by it
    TEST_ASSERT_EQUAL_INT32(
        0, test_restart_handle_small_frame(&api_context, 0, test_restart_timestamp(frame_number), frame_number));
    TEST_ASSERT_EQUAL_STRING(provizio_test_restart_warning, provizio_test_warning);
    TEST_ASSERT_EQUAL_INT32(3, callback_data->called_times);
    test_restart_assert_point_cloud(&callback_data->last_point_clouds[2], last_frames_before_restart[0],
                                    test_restart_timestamp(0), provizio_test_restart_total_points,
                                    provizio_test_restart_points_in_packet);
    test_restart_assert_point_cloud(&callback_data->last_point_clouds[1], last_frames_before_restart[1],
                                    test_restart_timestamp(1), provizio_test_restart_total_points,
                                    provizio_test_restart_points_in_packet);
    test_restart_assert_point_cloud(&callback_data->last_point_clouds[0], 0, test_restart_timestamp(frame_number),
                                    provizio_test_restart_points_in_small_frame,
                                    provizio_test_restart_points_in_small_frame);
    ++frame_number;

    // All the following frames get delivered as well, and the restart is not detected again
    provizio_test_warning[0] = '\0';
    for (uint32_t frame_index = 1; frame_index < num_frames_after_restart; ++frame_index)
    {
        TEST_ASSERT_EQUAL_INT32(0, test_restart_handle_small_frame(&api_context, frame_index,
                                                                   test_restart_timestamp(frame_number), frame_number));
        test_restart_assert_point_cloud(
            &callback_data->last_point_clouds[0], frame_index, test_restart_timestamp(frame_number),
            provizio_test_restart_points_in_small_frame, provizio_test_restart_points_in_small_frame);
        ++frame_number;
    }
    TEST_ASSERT_EQUAL_INT32(2 + (int32_t)num_frames_after_restart, callback_data->called_times);
    TEST_ASSERT_EQUAL_STRING("", provizio_test_warning);

    test_restart_finish(callback_data);
}

static void test_provizio_handle_radar_point_cloud_packet_frame_index_restart_one_incomplete(void)
{
    // A radar runs for a few frames, the last of them incomplete, then restarts its frame index. Post-restart frames
    // must neither be skipped, nor be merged into the incomplete point cloud of the same frame_index.
    const uint32_t incomplete_frame_index = 7;
    const uint32_t num_frames_after_restart = 10;

    provizio_radar_point_cloud_api_context api_context;
    test_provizio_radar_point_cloud_callback_data *callback_data = test_restart_init(&api_context);

    uint32_t frame_number = 0;
    for (uint32_t frame_index = 0; frame_index < incomplete_frame_index; ++frame_index)
    {
        TEST_ASSERT_EQUAL_INT32(0, test_restart_handle_small_frame(&api_context, frame_index,
                                                                   test_restart_timestamp(frame_number), frame_number));
        ++frame_number;
    }
    const uint64_t incomplete_frame_timestamp = test_restart_timestamp(frame_number);
    TEST_ASSERT_EQUAL_INT32(0, test_restart_handle_half_frame(&api_context, incomplete_frame_index,
                                                              incomplete_frame_timestamp, frame_number));
    ++frame_number;
    TEST_ASSERT_EQUAL_INT32((int32_t)incomplete_frame_index, callback_data->called_times);

    // The first frame after the restart: the incomplete point cloud gets returned first
    TEST_ASSERT_EQUAL_INT32(
        0, test_restart_handle_small_frame(&api_context, 0, test_restart_timestamp(frame_number), frame_number));
    TEST_ASSERT_EQUAL_STRING(provizio_test_restart_warning, provizio_test_warning);
    TEST_ASSERT_EQUAL_INT32((int32_t)incomplete_frame_index + 2, callback_data->called_times);
    test_restart_assert_point_cloud(&callback_data->last_point_clouds[1], incomplete_frame_index,
                                    incomplete_frame_timestamp, provizio_test_restart_total_points,
                                    provizio_test_restart_points_in_packet);
    test_restart_assert_point_cloud(&callback_data->last_point_clouds[0], 0, test_restart_timestamp(frame_number),
                                    provizio_test_restart_points_in_small_frame,
                                    provizio_test_restart_points_in_small_frame);
    ++frame_number;

    // All the following frames, including the one with the same frame_index as the incomplete one, are delivered
    // complete and on their own
    for (uint32_t frame_index = 1; frame_index < num_frames_after_restart; ++frame_index)
    {
        TEST_ASSERT_EQUAL_INT32(0, test_restart_handle_small_frame(&api_context, frame_index,
                                                                   test_restart_timestamp(frame_number), frame_number));
        test_restart_assert_point_cloud(
            &callback_data->last_point_clouds[0], frame_index, test_restart_timestamp(frame_number),
            provizio_test_restart_points_in_small_frame, provizio_test_restart_points_in_small_frame);
        ++frame_number;
    }
    TEST_ASSERT_EQUAL_INT32((int32_t)(incomplete_frame_index + 1 + num_frames_after_restart),
                            callback_data->called_times);

    test_restart_finish(callback_data);
}

static void test_provizio_handle_radar_point_cloud_packet_frame_index_restart_after_few_frames(void)
{
    // A radar restarts its frame index after just a few frames, the last 2 of them incomplete, so the frame index
    // drops by a few frames only (i.e. as could a late packet), but the timestamp tells it's a restart
    const uint32_t incomplete_frame_indices[2] = {2, 3};
    const uint32_t num_frames_after_restart = 6;

    provizio_radar_point_cloud_api_context api_context;
    test_provizio_radar_point_cloud_callback_data *callback_data = test_restart_init(&api_context);

    uint32_t frame_number = 0;
    for (uint32_t frame_index = 0; frame_index < incomplete_frame_indices[0]; ++frame_index)
    {
        TEST_ASSERT_EQUAL_INT32(0, test_restart_handle_small_frame(&api_context, frame_index,
                                                                   test_restart_timestamp(frame_number), frame_number));
        ++frame_number;
    }
    for (size_t i = 0; i < 2; ++i)
    {
        TEST_ASSERT_EQUAL_INT32(0, test_restart_handle_half_frame(&api_context, incomplete_frame_indices[i],
                                                                  test_restart_timestamp(frame_number), frame_number));
        ++frame_number;
    }
    TEST_ASSERT_EQUAL_INT32((int32_t)incomplete_frame_indices[0], callback_data->called_times);

    for (uint32_t frame_index = 0; frame_index < num_frames_after_restart; ++frame_index)
    {
        TEST_ASSERT_EQUAL_INT32(0, test_restart_handle_small_frame(&api_context, frame_index,
                                                                   test_restart_timestamp(frame_number), frame_number));
        test_restart_assert_point_cloud(
            &callback_data->last_point_clouds[0], frame_index, test_restart_timestamp(frame_number),
            provizio_test_restart_points_in_small_frame, provizio_test_restart_points_in_small_frame);
        if (frame_index == 0)
        {
            TEST_ASSERT_EQUAL_STRING(provizio_test_restart_warning, provizio_test_warning);
            TEST_ASSERT_EQUAL_UINT32(incomplete_frame_indices[0], callback_data->last_point_clouds[2].frame_index);
            TEST_ASSERT_EQUAL_UINT32(incomplete_frame_indices[1], callback_data->last_point_clouds[1].frame_index);
            TEST_ASSERT_EQUAL_UINT16(provizio_test_restart_points_in_packet,
                                     callback_data->last_point_clouds[1].num_points_received);
            provizio_test_warning[0] = '\0';
        }
        ++frame_number;
    }
    TEST_ASSERT_EQUAL_INT32((int32_t)(incomplete_frame_indices[0] + 2 + num_frames_after_restart),
                            callback_data->called_times);
    TEST_ASSERT_EQUAL_STRING("", provizio_test_warning);

    test_restart_finish(callback_data);
}

static void test_provizio_handle_radar_point_cloud_packet_late_packets_are_not_restart(void)
{
    // Packets of older frames arriving late (reordered) must keep being handled as before, i.e. not as a restart
    const uint32_t frame_indices[4] = {9, 10, 11, 12};

    provizio_radar_point_cloud_api_context api_context;
    test_provizio_radar_point_cloud_callback_data *callback_data = test_restart_init(&api_context);

    // The first halves of frames 10 and 11
    TEST_ASSERT_EQUAL_INT32(
        0, test_restart_handle_half_frame(&api_context, frame_indices[1], test_restart_timestamp(frame_indices[1]), 0));
    TEST_ASSERT_EQUAL_INT32(
        0, test_restart_handle_half_frame(&api_context, frame_indices[2], test_restart_timestamp(frame_indices[2]), 1));

    // The second half of frame 10 arrives late, and completes it
    TEST_ASSERT_EQUAL_INT32(
        0, test_restart_handle_half_frame(&api_context, frame_indices[1], test_restart_timestamp(frame_indices[1]), 2));
    TEST_ASSERT_EQUAL_INT32(1, callback_data->called_times);
    test_restart_assert_point_cloud(&callback_data->last_point_clouds[0], frame_indices[1],
                                    test_restart_timestamp(frame_indices[1]), provizio_test_restart_total_points,
                                    provizio_test_restart_total_points);

    // The first half of frame 12, so both frames 11 and 12 are being received now
    TEST_ASSERT_EQUAL_INT32(
        0, test_restart_handle_half_frame(&api_context, frame_indices[3], test_restart_timestamp(frame_indices[3]), 3));

    // A very late packet of frame 9 is skipped, as there is no room for it, but doesn't affect frames 11 and 12
    TEST_ASSERT_EQUAL_INT32(
        PROVIZIO_E_SKIPPED,
        test_restart_handle_half_frame(&api_context, frame_indices[0], test_restart_timestamp(frame_indices[0]), 4));
    TEST_ASSERT_EQUAL_INT32(1, callback_data->called_times);

    // The second halves of frames 11 and 12
    TEST_ASSERT_EQUAL_INT32(
        0, test_restart_handle_half_frame(&api_context, frame_indices[2], test_restart_timestamp(frame_indices[2]), 5));
    TEST_ASSERT_EQUAL_INT32(
        0, test_restart_handle_half_frame(&api_context, frame_indices[3], test_restart_timestamp(frame_indices[3]), 6));
    TEST_ASSERT_EQUAL_INT32(3, callback_data->called_times);
    test_restart_assert_point_cloud(&callback_data->last_point_clouds[1], frame_indices[2],
                                    test_restart_timestamp(frame_indices[2]), provizio_test_restart_total_points,
                                    provizio_test_restart_total_points);
    test_restart_assert_point_cloud(&callback_data->last_point_clouds[0], frame_indices[3],
                                    test_restart_timestamp(frame_indices[3]), provizio_test_restart_total_points,
                                    provizio_test_restart_total_points);

    TEST_ASSERT_EQUAL_STRING("", provizio_test_warning);

    test_restart_finish(callback_data);
}

static void test_provizio_handle_radar_point_cloud_packet_frame_index_restart_threshold(void)
{
    // A radar restarting its clock along with its frame index: timestamps after the restart are older, so only the
    // frame index drop exceeding PROVIZIO__RADAR_API_FRAME_INDEX_RESTART_THRESHOLD tells it's a restart
    const uint32_t incomplete_frame_indices[2] = {PROVIZIO__RADAR_API_FRAME_INDEX_RESTART_THRESHOLD + 36,
                                                  PROVIZIO__RADAR_API_FRAME_INDEX_RESTART_THRESHOLD + 37};
    const uint32_t not_a_restart_frame_index =
        incomplete_frame_indices[1] - PROVIZIO__RADAR_API_FRAME_INDEX_RESTART_THRESHOLD;
    const uint32_t restart_frame_index = not_a_restart_frame_index - 1;

    provizio_radar_point_cloud_api_context api_context;
    test_provizio_radar_point_cloud_callback_data *callback_data = test_restart_init(&api_context);

    for (size_t i = 0; i < 2; ++i)
    {
        TEST_ASSERT_EQUAL_INT32(0, test_restart_handle_half_frame(&api_context, incomplete_frame_indices[i],
                                                                  test_restart_timestamp(incomplete_frame_indices[i]),
                                                                  (uint32_t)i));
    }

    // Not lower than the latest frame index by more than the threshold: may be a late packet, so it's skipped as such
    TEST_ASSERT_EQUAL_INT32(PROVIZIO_E_SKIPPED,
                            test_restart_handle_small_frame(&api_context, not_a_restart_frame_index, 0, 2));
    TEST_ASSERT_EQUAL_INT32(0, callback_data->called_times);
    TEST_ASSERT_EQUAL_STRING("", provizio_test_warning);

    // Lower by more than the threshold: a restart
    TEST_ASSERT_EQUAL_INT32(0, test_restart_handle_small_frame(&api_context, restart_frame_index, 0, 3));
    TEST_ASSERT_EQUAL_STRING(provizio_test_restart_warning, provizio_test_warning);
    TEST_ASSERT_EQUAL_INT32(3, callback_data->called_times);
    TEST_ASSERT_EQUAL_UINT32(incomplete_frame_indices[0], callback_data->last_point_clouds[2].frame_index);
    TEST_ASSERT_EQUAL_UINT32(incomplete_frame_indices[1], callback_data->last_point_clouds[1].frame_index);
    test_restart_assert_point_cloud(&callback_data->last_point_clouds[0], restart_frame_index, 0,
                                    provizio_test_restart_points_in_small_frame,
                                    provizio_test_restart_points_in_small_frame);

    // The following frames are delivered as usual
    TEST_ASSERT_EQUAL_INT32(0, test_restart_handle_small_frame(&api_context, restart_frame_index + 1, 1, 4));
    TEST_ASSERT_EQUAL_INT32(4, callback_data->called_times);
    TEST_ASSERT_EQUAL_UINT32(restart_frame_index + 1, callback_data->last_point_clouds[0].frame_index);

    test_restart_finish(callback_data);
}

static void test_provizio_handle_radar_point_cloud_packet_frame_index_restart_same_frame_index(void)
{
    // A radar restarts its frame index while its very first frame, incomplete, is still being received. The first frame
    // after the restart has the same frame_index, but it's another frame, as its timestamp tells, so it must not be
    // merged into the incomplete point cloud
    const uint32_t frame_index = 0;

    provizio_radar_point_cloud_api_context api_context;
    test_provizio_radar_point_cloud_callback_data *callback_data = test_restart_init(&api_context);

    TEST_ASSERT_EQUAL_INT32(0, test_restart_handle_half_frame(&api_context, frame_index, test_restart_timestamp(0), 0));
    TEST_ASSERT_EQUAL_INT32(0, callback_data->called_times);

    // The first frame after the restart: the incomplete point cloud gets returned first
    TEST_ASSERT_EQUAL_INT32(0,
                            test_restart_handle_small_frame(&api_context, frame_index, test_restart_timestamp(1), 1));
    TEST_ASSERT_EQUAL_STRING(provizio_test_restart_warning, provizio_test_warning);
    TEST_ASSERT_EQUAL_INT32(2, callback_data->called_times);
    test_restart_assert_point_cloud(&callback_data->last_point_clouds[1], frame_index, test_restart_timestamp(0),
                                    provizio_test_restart_total_points, provizio_test_restart_points_in_packet);
    test_restart_assert_point_cloud(&callback_data->last_point_clouds[0], frame_index, test_restart_timestamp(1),
                                    provizio_test_restart_points_in_small_frame,
                                    provizio_test_restart_points_in_small_frame);

    test_restart_finish(callback_data);
}

static void test_provizio_handle_radar_point_cloud_packet_frame_index_restart_clock_reset_few_frames(void)
{
    // A radar restarting its clock along with its frame index after just a few frames, i.e. with neither the timestamp
    // nor the frame index drop telling it's a restart. Until the frame index after the restart reaches the one of a
    // point cloud still being received, its frames can't be told apart from late packets, and get skipped as such.
    // Then, as its timestamp differs, it's recognized as another frame, i.e. a restart, rather than merged into it.
    const uint32_t incomplete_frame_indices[2] = {5, 6};
    const uint64_t clock_reset_timestamp = 1000000000ULL; // 1s since the Unix Epoch

    provizio_radar_point_cloud_api_context api_context;
    test_provizio_radar_point_cloud_callback_data *callback_data = test_restart_init(&api_context);

    for (size_t i = 0; i < 2; ++i)
    {
        TEST_ASSERT_EQUAL_INT32(0, test_restart_handle_half_frame(&api_context, incomplete_frame_indices[i],
                                                                  test_restart_timestamp(incomplete_frame_indices[i]),
                                                                  (uint32_t)i));
    }

    uint32_t frame_index = 0;
    for (; frame_index < incomplete_frame_indices[0]; ++frame_index)
    {
        TEST_ASSERT_EQUAL_INT32(
            PROVIZIO_E_SKIPPED,
            test_restart_handle_small_frame(
                &api_context, frame_index,
                clock_reset_timestamp + ((uint64_t)frame_index * provizio_test_restart_frame_period), 2 + frame_index));
    }
    TEST_ASSERT_EQUAL_INT32(0, callback_data->called_times);
    TEST_ASSERT_EQUAL_STRING("", provizio_test_warning);

    // Both incomplete point clouds get returned, older first, followed by the new frame with the same frame_index
    const uint64_t timestamp = clock_reset_timestamp + ((uint64_t)frame_index * provizio_test_restart_frame_period);
    TEST_ASSERT_EQUAL_INT32(0, test_restart_handle_small_frame(&api_context, frame_index, timestamp, 2 + frame_index));
    TEST_ASSERT_EQUAL_STRING(provizio_test_restart_warning, provizio_test_warning);
    TEST_ASSERT_EQUAL_INT32(3, callback_data->called_times);
    test_restart_assert_point_cloud(&callback_data->last_point_clouds[2], incomplete_frame_indices[0],
                                    test_restart_timestamp(incomplete_frame_indices[0]),
                                    provizio_test_restart_total_points, provizio_test_restart_points_in_packet);
    test_restart_assert_point_cloud(&callback_data->last_point_clouds[1], incomplete_frame_indices[1],
                                    test_restart_timestamp(incomplete_frame_indices[1]),
                                    provizio_test_restart_total_points, provizio_test_restart_points_in_packet);
    test_restart_assert_point_cloud(&callback_data->last_point_clouds[0], frame_index, timestamp,
                                    provizio_test_restart_points_in_small_frame,
                                    provizio_test_restart_points_in_small_frame);

    // The following frames are delivered as usual, including the one with the same frame_index as the other
    // incomplete point cloud
    ++frame_index;
    TEST_ASSERT_EQUAL_INT32(0, test_restart_handle_small_frame(&api_context, frame_index,
                                                               timestamp + provizio_test_restart_frame_period,
                                                               2 + frame_index));
    TEST_ASSERT_EQUAL_INT32(4, callback_data->called_times);
    test_restart_assert_point_cloud(
        &callback_data->last_point_clouds[0], frame_index, timestamp + provizio_test_restart_frame_period,
        provizio_test_restart_points_in_small_frame, provizio_test_restart_points_in_small_frame);

    test_restart_finish(callback_data);
}

static void test_provizio_handle_radar_point_cloud_packet_late_packets_with_placeholder_timestamps_are_not_restart(void)
{
    // A radar not filling timestamps in (i.e. all of them are 0): late packets of older frames still must not be taken
    // for a restart
    const uint32_t frame_indices[2] = {10, 11};

    provizio_radar_point_cloud_api_context api_context;
    test_provizio_radar_point_cloud_callback_data *callback_data = test_restart_init(&api_context);

    TEST_ASSERT_EQUAL_INT32(0, test_restart_handle_half_frame(&api_context, frame_indices[0], 0, 0));
    TEST_ASSERT_EQUAL_INT32(0, test_restart_handle_half_frame(&api_context, frame_indices[1], 0, 1));

    // The second half of frame 10 arrives late, and completes it
    TEST_ASSERT_EQUAL_INT32(0, test_restart_handle_half_frame(&api_context, frame_indices[0], 0, 2));
    TEST_ASSERT_EQUAL_INT32(1, callback_data->called_times);
    test_restart_assert_point_cloud(&callback_data->last_point_clouds[0], frame_indices[0], 0,
                                    provizio_test_restart_total_points, provizio_test_restart_total_points);

    // So does the second half of frame 11
    TEST_ASSERT_EQUAL_INT32(0, test_restart_handle_half_frame(&api_context, frame_indices[1], 0, 3));
    TEST_ASSERT_EQUAL_INT32(2, callback_data->called_times);
    test_restart_assert_point_cloud(&callback_data->last_point_clouds[0], frame_indices[1], 0,
                                    provizio_test_restart_total_points, provizio_test_restart_total_points);

    TEST_ASSERT_EQUAL_STRING("", provizio_test_warning);

    test_restart_finish(callback_data);
}

static void test_provizio_handle_radar_point_cloud_packet_late_packet_between_frames_is_not_restart(void)
{
    // A late packet of a frame between the 2 being received is timestamped later than the older of them, but it's not
    // a restart, as it's still older than the newer of them
    const uint32_t frame_indices[3] = {9, 10, 12};

    provizio_radar_point_cloud_api_context api_context;
    test_provizio_radar_point_cloud_callback_data *callback_data = test_restart_init(&api_context);

    TEST_ASSERT_EQUAL_INT32(
        0, test_restart_handle_half_frame(&api_context, frame_indices[0], test_restart_timestamp(frame_indices[0]), 0));
    TEST_ASSERT_EQUAL_INT32(
        0, test_restart_handle_half_frame(&api_context, frame_indices[2], test_restart_timestamp(frame_indices[2]), 1));

    // The late packet of frame 10 evicts the older incomplete point cloud, as usual
    TEST_ASSERT_EQUAL_INT32(
        0, test_restart_handle_half_frame(&api_context, frame_indices[1], test_restart_timestamp(frame_indices[1]), 2));
    TEST_ASSERT_EQUAL_INT32(1, callback_data->called_times);
    test_restart_assert_point_cloud(&callback_data->last_point_clouds[0], frame_indices[0],
                                    test_restart_timestamp(frame_indices[0]), provizio_test_restart_total_points,
                                    provizio_test_restart_points_in_packet);

    // Frames 10 and 12 get completed as usual
    TEST_ASSERT_EQUAL_INT32(
        0, test_restart_handle_half_frame(&api_context, frame_indices[1], test_restart_timestamp(frame_indices[1]), 3));
    TEST_ASSERT_EQUAL_INT32(
        0, test_restart_handle_half_frame(&api_context, frame_indices[2], test_restart_timestamp(frame_indices[2]), 4));
    TEST_ASSERT_EQUAL_INT32(3, callback_data->called_times);
    test_restart_assert_point_cloud(&callback_data->last_point_clouds[1], frame_indices[1],
                                    test_restart_timestamp(frame_indices[1]), provizio_test_restart_total_points,
                                    provizio_test_restart_total_points);
    test_restart_assert_point_cloud(&callback_data->last_point_clouds[0], frame_indices[2],
                                    test_restart_timestamp(frame_indices[2]), provizio_test_restart_total_points,
                                    provizio_test_restart_total_points);

    TEST_ASSERT_EQUAL_STRING("", provizio_test_warning);

    test_restart_finish(callback_data);
}

static void test_provizio_handle_radar_point_cloud_packet_frame_index_restart_after_empty_frame(void)
{
    // An empty frame (with no points) leaves no point cloud being received, so it must not make the packets following
    // a restart look like another restart
    const uint32_t incomplete_frame_index = 19;
    const uint32_t empty_frame_index = 20;

    provizio_radar_point_cloud_api_context api_context;
    test_provizio_radar_point_cloud_callback_data *callback_data = test_restart_init(&api_context);

    TEST_ASSERT_EQUAL_INT32(
        0, test_restart_handle_half_frame(&api_context, incomplete_frame_index, test_restart_timestamp(0), 0));
    TEST_ASSERT_EQUAL_INT32(PROVIZIO_E_SKIPPED, test_restart_handle_packet(&api_context, empty_frame_index,
                                                                           test_restart_timestamp(1), 0, 0, 1));
    TEST_ASSERT_EQUAL_INT32(0, callback_data->called_times);

    // The first half of the first frame after the restart: the incomplete point cloud gets returned
    TEST_ASSERT_EQUAL_INT32(0, test_restart_handle_half_frame(&api_context, 0, test_restart_timestamp(2), 2));
    TEST_ASSERT_EQUAL_STRING(provizio_test_restart_warning, provizio_test_warning);
    TEST_ASSERT_EQUAL_INT32(1, callback_data->called_times);
    test_restart_assert_point_cloud(&callback_data->last_point_clouds[0], incomplete_frame_index,
                                    test_restart_timestamp(0), provizio_test_restart_total_points,
                                    provizio_test_restart_points_in_packet);
    provizio_test_warning[0] = '\0';

    // Its second half completes it
    TEST_ASSERT_EQUAL_INT32(0, test_restart_handle_half_frame(&api_context, 0, test_restart_timestamp(2), 3));
    TEST_ASSERT_EQUAL_INT32(2, callback_data->called_times);
    test_restart_assert_point_cloud(&callback_data->last_point_clouds[0], 0, test_restart_timestamp(2),
                                    provizio_test_restart_total_points, provizio_test_restart_total_points);
    TEST_ASSERT_EQUAL_STRING("", provizio_test_warning);

    test_restart_finish(callback_data);
}

static void test_provizio_handle_radar_point_cloud_packet_frame_indices_overflow_two_incomplete(void)
{
    // Frame indices overflow is still handled by resetting the API state, i.e. dropping incomplete point clouds
    const uint32_t frame_indices_before_overflow[2] = {0xfffffffeU, 0xffffffffU};
    const uint32_t num_frames_after_overflow = 4;

    provizio_radar_point_cloud_api_context api_context;
    test_provizio_radar_point_cloud_callback_data *callback_data = test_restart_init(&api_context);

    uint32_t frame_number = 0;
    for (size_t i = 0; i < 2; ++i)
    {
        TEST_ASSERT_EQUAL_INT32(0, test_restart_handle_half_frame(&api_context, frame_indices_before_overflow[i],
                                                                  test_restart_timestamp(frame_number), frame_number));
        ++frame_number;
    }

    for (uint32_t frame_index = 0; frame_index < num_frames_after_overflow; ++frame_index)
    {
        TEST_ASSERT_EQUAL_INT32(0, test_restart_handle_small_frame(&api_context, frame_index,
                                                                   test_restart_timestamp(frame_number), frame_number));
        test_restart_assert_point_cloud(
            &callback_data->last_point_clouds[0], frame_index, test_restart_timestamp(frame_number),
            provizio_test_restart_points_in_small_frame, provizio_test_restart_points_in_small_frame);
        if (frame_index == 0)
        {
            TEST_ASSERT_EQUAL_STRING(
                "provizio_get_point_cloud_being_received: frame indices overflow detected - resetting API state",
                provizio_test_warning);
        }
        ++frame_number;
    }
    TEST_ASSERT_EQUAL_INT32((int32_t)num_frames_after_overflow, callback_data->called_times);

    test_restart_finish(callback_data);
}

static void test_provizio_handle_radar_point_cloud_packet_frame_indices_overflow_other_radar(void)
{
    // A packet of another radar is skipped, so it must neither reset the API state on frame indices overflow, nor get
    // the context assigned to that radar
    const uint32_t frame_index_before_overflow = 0xfffffffeU;

    provizio_radar_point_cloud_api_context api_context;
    test_provizio_radar_point_cloud_callback_data *callback_data = test_restart_init(&api_context);

    TEST_ASSERT_EQUAL_INT32(
        0, test_restart_handle_half_frame(&api_context, frame_index_before_overflow, test_restart_timestamp(0), 0));

    provizio_radar_point_cloud_packet packet;
    create_test_pointcloud_packet(&packet, 0, test_restart_timestamp(1), provizio_radar_position_rear_center,
                                  provizio_radar_range_medium, provizio_test_restart_points_in_small_frame,
                                  provizio_test_restart_points_in_small_frame);
    TEST_ASSERT_EQUAL_INT32(PROVIZIO_E_SKIPPED,
                            provizio_handle_radar_point_cloud_packet(
                                &api_context, &packet, provizio_radar_point_cloud_packet_size(&packet.header)));
    TEST_ASSERT_EQUAL_UINT16(provizio_test_restart_radar_position_id, api_context.radar_position_id);
    TEST_ASSERT_EQUAL_STRING("", provizio_test_warning);

    // The incomplete point cloud is still being received, so its second half completes it
    TEST_ASSERT_EQUAL_INT32(
        0, test_restart_handle_half_frame(&api_context, frame_index_before_overflow, test_restart_timestamp(0), 2));
    TEST_ASSERT_EQUAL_INT32(1, callback_data->called_times);
    test_restart_assert_point_cloud(&callback_data->last_point_clouds[0], frame_index_before_overflow,
                                    test_restart_timestamp(0), provizio_test_restart_total_points,
                                    provizio_test_restart_total_points);

    // While frame indices overflow of the radar itself still resets the API state, keeping the context assigned to it
    TEST_ASSERT_EQUAL_INT32(0, test_restart_handle_small_frame(&api_context, 0, test_restart_timestamp(2), 3));
    TEST_ASSERT_EQUAL_STRING(
        "provizio_get_point_cloud_being_received: frame indices overflow detected - resetting API state",
        provizio_test_warning);
    TEST_ASSERT_EQUAL_UINT16(provizio_test_restart_radar_position_id, api_context.radar_position_id);
    TEST_ASSERT_EQUAL_INT32(2, callback_data->called_times);
    TEST_ASSERT_EQUAL_UINT32(0, callback_data->last_point_clouds[0].frame_index);

    test_restart_finish(callback_data);
}

int provizio_run_test_radar_point_cloud(void)
{
    memset(provizio_test_warning, 0, sizeof(provizio_test_warning));
    memset(provizio_test_error, 0, sizeof(provizio_test_error));

    UNITY_BEGIN();

    RUN_TEST(test_provizio_radar_point_cloud_packet_size);
    RUN_TEST(test_provizio_check_radar_point_cloud_packet);
    RUN_TEST(test_provizio_handle_radar_point_cloud_packet_warnings);
    RUN_TEST(test_provizio_handle_radars_point_cloud_packet_bad_packet);
    RUN_TEST(test_provizio_radar_point_cloud_api_context_assign);
    RUN_TEST(test_provizio_handle_possible_radar_point_cloud_packet_wrong_packet_size);
    RUN_TEST(test_provizio_handle_possible_radar_point_cloud_packet_wrong_packet_type);
    RUN_TEST(test_provizio_handle_possible_radar_point_cloud_packet_wrong_protocol_version);
    RUN_TEST(test_provizio_handle_possible_radar_point_cloud_packet_ok);
    RUN_TEST(test_provizio_handle_possible_radars_point_cloud_packet_ok);
    RUN_TEST(test_provizio_handle_possible_radars_point_cloud_packet_ground_velocity);
    RUN_TEST(test_provizio_handle_possible_radars_point_cloud_packet_v1);
    RUN_TEST(test_provizio_check_radar_point_cloud_packet_v1);
    RUN_TEST(test_provizio_handle_radar_point_cloud_packet_frame_index_restart_two_incomplete);
    RUN_TEST(test_provizio_handle_radar_point_cloud_packet_frame_index_restart_one_incomplete);
    RUN_TEST(test_provizio_handle_radar_point_cloud_packet_frame_index_restart_after_few_frames);
    RUN_TEST(test_provizio_handle_radar_point_cloud_packet_late_packets_are_not_restart);
    RUN_TEST(test_provizio_handle_radar_point_cloud_packet_frame_index_restart_threshold);
    RUN_TEST(test_provizio_handle_radar_point_cloud_packet_frame_index_restart_same_frame_index);
    RUN_TEST(test_provizio_handle_radar_point_cloud_packet_frame_index_restart_clock_reset_few_frames);
    RUN_TEST(test_provizio_handle_radar_point_cloud_packet_late_packets_with_placeholder_timestamps_are_not_restart);
    RUN_TEST(test_provizio_handle_radar_point_cloud_packet_late_packet_between_frames_is_not_restart);
    RUN_TEST(test_provizio_handle_radar_point_cloud_packet_frame_index_restart_after_empty_frame);
    RUN_TEST(test_provizio_handle_radar_point_cloud_packet_frame_indices_overflow_two_incomplete);
    RUN_TEST(test_provizio_handle_radar_point_cloud_packet_frame_indices_overflow_other_radar);

    return UNITY_END();
}
