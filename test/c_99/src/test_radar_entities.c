// Copyright 2025 Provizio Ltd.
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

#include "provizio/radar_api/entities.h"
#include "provizio/radar_api/errno.h"
#include "provizio/util.h"

#include "test_entities_callbacks.h"
#include "test_entities_helpers.h"

enum
{
    test_message_length = 1024
};
static char provizio_test_warning[test_message_length]; // NOLINT: non-const global by design
static char provizio_test_error[test_message_length];   // NOLINT: non-const global by design

static const float provizio_test_entities_offset_step = 1.0F;
static const float provizio_test_entities_reset_offset_multiplier = 2.0F;
static const float provizio_test_entities_helper_min_value = 5.0F;
static const float provizio_test_entities_helper_inverted_min_value = 10.0F;
static const float provizio_test_entities_zero = 0.0F;
static const float provizio_test_entities_helper_tolerance = 0.0001F;

static void test_provizio_on_warning(const char *warning)
{
    strncpy(provizio_test_warning, warning, test_message_length - 1);
}

static void test_provizio_on_error(const char *error)
{
    strncpy(provizio_test_error, error, test_message_length - 1);
}

void test_provizio_radar_entities_callback(const provizio_radar_entities_frame *entities_frame,
                                           provizio_radar_entities_api_context *context)
{
    test_provizio_radar_entities_callback_data *data = (test_provizio_radar_entities_callback_data *)context->user_data;

    ++data->called_times;

    memmove(&data->last_entities_frames[1], &data->last_entities_frames[0],
            sizeof(provizio_radar_entities_frame) * (PROVIZIO__TEST_CALLBACK_DATA_NUM_ENTITIES_FRAMES - 1));

    data->last_entities_frames[0] = *entities_frame;
}

static void test_provizio_radar_entities_packet_size(void)
{
    provizio_radar_entities_packet_header header;
    memset(&header, 0, sizeof(header));

    provizio_set_protocol_field_uint16_t(&header.num_entities_in_packet, 0);
    TEST_ASSERT_EQUAL_UINT64(sizeof(header), provizio_radar_entities_packet_size(&header));

    provizio_set_protocol_field_uint16_t(&header.num_entities_in_packet, 1);
    TEST_ASSERT_EQUAL_UINT64(sizeof(header) + sizeof(provizio_radar_entity),
                             provizio_radar_entities_packet_size(&header));

    provizio_set_protocol_field_uint16_t(&header.num_entities_in_packet, 2);
    TEST_ASSERT_EQUAL_UINT64(sizeof(header) + sizeof(provizio_radar_entity) * 2, // NOLINT
                             provizio_radar_entities_packet_size(&header));

    provizio_set_protocol_field_uint16_t(&header.num_entities_in_packet, PROVIZIO__MAX_RADAR_ENTITIES_PER_UDP_PACKET);
    TEST_ASSERT_EQUAL_UINT64(sizeof(header) +
                                 (sizeof(provizio_radar_entity) * PROVIZIO__MAX_RADAR_ENTITIES_PER_UDP_PACKET),
                             provizio_radar_entities_packet_size(&header));

    provizio_set_on_warning(&test_provizio_on_warning);
    provizio_set_protocol_field_uint16_t(&header.num_entities_in_packet,
                                         PROVIZIO__MAX_RADAR_ENTITIES_PER_UDP_PACKET + 1);
    TEST_ASSERT_EQUAL_UINT64(0, provizio_radar_entities_packet_size(&header));
    TEST_ASSERT_EQUAL_STRING("provizio_radar_entities_packet_size: num_entities_in_packet exceeds "
                             "PROVIZIO__MAX_RADAR_ENTITIES_PER_UDP_PACKET!",
                             provizio_test_warning);
    provizio_set_on_warning(NULL);
}

static void test_provizio_check_radar_entities_packet(void)
{
    const uint16_t num_entities = 8;

    provizio_set_on_error(&test_provizio_on_error);

    test_provizio_radar_entities_callback_data *callback_data =
        (test_provizio_radar_entities_callback_data *)malloc(sizeof(test_provizio_radar_entities_callback_data));
    memset(callback_data, 0, sizeof(test_provizio_radar_entities_callback_data));

    provizio_radar_entities_api_context api_context;
    provizio_radar_entities_api_context_init(&test_provizio_radar_entities_callback, callback_data, &api_context);
    TEST_ASSERT_NOT_EQUAL(NULL, api_context.callback);

    provizio_radar_entities_packet packet;
    memset(&packet, 0, sizeof(packet));

    TEST_ASSERT_EQUAL_INT32(
        PROVIZIO_E_PROTOCOL,
        provizio_handle_entities_packet(&api_context, &packet, sizeof(provizio_radar_api_protocol_header) - 1));
    TEST_ASSERT_EQUAL_STRING("provizio_check_radar_entities_packet: insufficient packet_size", provizio_test_error);

    provizio_set_protocol_field_uint16_t(&packet.header.protocol_header.packet_type,
                                         PROVIZIO__RADAR_API_ENTITIES_PACKET_TYPE + 1);
    TEST_ASSERT_EQUAL_INT32(PROVIZIO_E_PROTOCOL,
                            provizio_handle_entities_packet(&api_context, &packet, sizeof(packet)));
    TEST_ASSERT_EQUAL_STRING("provizio_check_radar_entities_packet: unexpected packet_type", provizio_test_error);
    provizio_set_protocol_field_uint16_t(&packet.header.protocol_header.packet_type,
                                         PROVIZIO__RADAR_API_ENTITIES_PACKET_TYPE);

    provizio_set_protocol_field_uint16_t(&packet.header.protocol_header.protocol_version,
                                         PROVIZIO__RADAR_API_ENTITY_PROTOCOL_VERSION + 1);
    TEST_ASSERT_EQUAL_INT32(PROVIZIO_E_PROTOCOL,
                            provizio_handle_entities_packet(&api_context, &packet, sizeof(packet)));
    TEST_ASSERT_EQUAL_STRING("provizio_check_radar_entities_packet: Incompatible protocol version",
                             provizio_test_error);
    provizio_set_protocol_field_uint16_t(&packet.header.protocol_header.protocol_version,
                                         PROVIZIO__RADAR_API_ENTITY_PROTOCOL_VERSION);

    TEST_ASSERT_EQUAL_INT32(
        PROVIZIO_E_PROTOCOL,
        provizio_handle_entities_packet(&api_context, &packet, sizeof(provizio_radar_entities_packet_header) - 1));
    TEST_ASSERT_EQUAL_STRING("provizio_check_radar_entities_packet: insufficient packet_size", provizio_test_error);

    provizio_set_protocol_field_uint16_t(&packet.header.num_entities_in_packet,
                                         PROVIZIO__MAX_RADAR_ENTITIES_PER_UDP_PACKET + 1);
    TEST_ASSERT_EQUAL_INT32(PROVIZIO_E_PROTOCOL,
                            provizio_handle_entities_packet(&api_context, &packet, sizeof(packet)));
    TEST_ASSERT_EQUAL_STRING("provizio_check_radar_entities_packet: incorrect num_entities_in_packet",
                             provizio_test_error);
    provizio_set_protocol_field_uint16_t(&packet.header.num_entities_in_packet, num_entities);

    TEST_ASSERT_EQUAL_INT32(PROVIZIO_E_PROTOCOL,
                            provizio_handle_entities_packet(&api_context, &packet,
                                                            provizio_radar_entities_packet_size(&packet.header) - 1));
    TEST_ASSERT_EQUAL_STRING("provizio_check_radar_entities_packet: incorrect packet_size", provizio_test_error);
    TEST_ASSERT_EQUAL_INT32(PROVIZIO_E_PROTOCOL,
                            provizio_handle_entities_packet(&api_context, &packet,
                                                            provizio_radar_entities_packet_size(&packet.header) + 1));
    TEST_ASSERT_EQUAL_STRING("provizio_check_radar_entities_packet: incorrect packet_size", provizio_test_error);

    provizio_set_protocol_field_uint16_t(&packet.header.radar_position_id, provizio_radar_position_unknown);
    TEST_ASSERT_EQUAL_INT32(
        PROVIZIO_E_PROTOCOL,
        provizio_handle_entities_packet(&api_context, &packet, provizio_radar_entities_packet_size(&packet.header)));
    TEST_ASSERT_EQUAL_STRING("provizio_check_radar_entities_packet: the value of radar_position_id can't be "
                             "provizio_radar_position_unknown",
                             provizio_test_error);
    provizio_set_protocol_field_uint16_t(&packet.header.radar_position_id, provizio_radar_position_front_center);

    provizio_set_protocol_field_uint16_t(&packet.header.total_entities_in_frame,
                                         PROVIZIO__MAX_RADAR_ENTITIES_PER_FRAME + 1);
    TEST_ASSERT_EQUAL_INT32(
        PROVIZIO_E_PROTOCOL,
        provizio_handle_entities_packet(&api_context, &packet, provizio_radar_entities_packet_size(&packet.header)));
    TEST_ASSERT_EQUAL_STRING("provizio_check_radar_entities_packet: total_entities_in_frame exceeds "
                             "PROVIZIO__MAX_RADAR_ENTITIES_PER_FRAME",
                             provizio_test_error);
    provizio_set_protocol_field_uint16_t(&packet.header.total_entities_in_frame, num_entities);

    provizio_set_protocol_field_uint16_t(&packet.header.num_entities_in_packet, num_entities + 1);
    TEST_ASSERT_EQUAL_INT32(
        PROVIZIO_E_PROTOCOL,
        provizio_handle_entities_packet(&api_context, &packet, provizio_radar_entities_packet_size(&packet.header)));
    TEST_ASSERT_EQUAL_STRING("provizio_check_radar_entities_packet: num_entities_in_packet exceeds "
                             "total_entities_in_frame",
                             provizio_test_error);
    provizio_set_protocol_field_uint16_t(&packet.header.num_entities_in_packet, num_entities);

    free(callback_data);
    provizio_set_on_error(NULL);
}

static void test_provizio_handle_entities_packet_warnings(void)
{
    const uint32_t frame_index = 1;
    const uint64_t timestamp = 2;
    const uint16_t radar_position_id = provizio_radar_position_front_center;
    const uint16_t radar_range = provizio_radar_range_long;
    const uint16_t num_entities = 4;

    provizio_radar_entities_api_context api_context;
    test_provizio_radar_entities_callback_data *callback_data =
        (test_provizio_radar_entities_callback_data *)malloc(sizeof(test_provizio_radar_entities_callback_data));
    memset(callback_data, 0, sizeof(test_provizio_radar_entities_callback_data));
    provizio_radar_entities_api_context_init(&test_provizio_radar_entities_callback, callback_data, &api_context);

    provizio_radar_entities_packet packet;
    TEST_ASSERT_EQUAL_INT32(0, provizio_test_create_entities_packet(&packet, frame_index, timestamp, radar_position_id,
                                                                    radar_range, num_entities, 1, 0.0F));

    TEST_ASSERT_EQUAL_INT32(
        0, provizio_handle_entities_packet(&api_context, &packet, provizio_radar_entities_packet_size(&packet.header)));

    provizio_set_on_warning(&test_provizio_on_warning);

    packet.radar_entities[0].x_meters +=
        provizio_test_entities_offset_step; // So the packet is not detected as duplicated
    provizio_set_protocol_field_uint16_t(&packet.header.total_entities_in_frame, num_entities + 1);
    TEST_ASSERT_EQUAL_INT32(
        0, provizio_handle_entities_packet(&api_context, &packet, provizio_radar_entities_packet_size(&packet.header)));
    TEST_ASSERT_EQUAL_STRING("provizio_get_entities_frame_being_received: num_entities_expected mismatch across "
                             "different packets of the same frame",
                             provizio_test_warning);
    provizio_set_protocol_field_uint16_t(&packet.header.total_entities_in_frame, num_entities);

    packet.radar_entities[0].x_meters +=
        provizio_test_entities_offset_step; // So the packet is not detected as duplicated
    provizio_set_protocol_field_uint16_t(&packet.header.radar_range, provizio_radar_range_medium);
    TEST_ASSERT_EQUAL_INT32(
        0, provizio_handle_entities_packet(&api_context, &packet, provizio_radar_entities_packet_size(&packet.header)));
    TEST_ASSERT_EQUAL_STRING("provizio_get_entities_frame_being_received: radar_range mismatch across different "
                             "packets of the same frame",
                             provizio_test_warning);

    provizio_set_on_warning(NULL);
    free(callback_data);
}

static void test_provizio_return_entities_frame_returns_older_first(void)
{
    const uint32_t frame_indices[2] = {10U, 11U};
    const uint16_t radar_position_id = provizio_radar_position_front_left;
    const uint16_t total_entities_in_first_frame = 3;
    const uint16_t total_entities_in_second_frame = 1;

    test_provizio_radar_entities_callback_data *callback_data =
        (test_provizio_radar_entities_callback_data *)malloc(sizeof(test_provizio_radar_entities_callback_data));
    TEST_ASSERT_NOT_EQUAL(NULL, callback_data);
    memset(callback_data, 0, sizeof(test_provizio_radar_entities_callback_data));

    provizio_radar_entities_api_context api_context;
    provizio_radar_entities_api_context_init(&test_provizio_radar_entities_callback, callback_data, &api_context);

    provizio_radar_entities_packet packet;
    TEST_ASSERT_EQUAL_INT32(0, provizio_test_create_entities_packet(
                                   &packet, frame_indices[0], 100U, radar_position_id, provizio_radar_range_short,
                                   total_entities_in_first_frame, total_entities_in_first_frame - 1, 0.0F));
    TEST_ASSERT_EQUAL_INT32(
        0, provizio_handle_entities_packet(&api_context, &packet, provizio_radar_entities_packet_size(&packet.header)));
    TEST_ASSERT_EQUAL_INT32(0, callback_data->called_times);

    TEST_ASSERT_EQUAL_INT32(
        0, provizio_test_create_entities_packet(&packet, frame_indices[1], 200U, radar_position_id,
                                                provizio_radar_range_short, total_entities_in_second_frame,
                                                total_entities_in_second_frame, provizio_test_entities_offset_step));
    TEST_ASSERT_EQUAL_INT32(
        0, provizio_handle_entities_packet(&api_context, &packet, provizio_radar_entities_packet_size(&packet.header)));

    TEST_ASSERT_EQUAL_INT32(2, callback_data->called_times);
    TEST_ASSERT_EQUAL_UINT32(frame_indices[0], callback_data->last_entities_frames[1].frame_index);
    TEST_ASSERT_EQUAL_UINT32(frame_indices[1], callback_data->last_entities_frames[0].frame_index);

    free(callback_data);
}

static void test_provizio_handle_entities_packet_empty_frame(void)
{
    const uint32_t frame_index = 42U;
    const uint64_t timestamp = 200U;
    const uint16_t radar_position_id = provizio_radar_position_rear_right;

    test_provizio_radar_entities_callback_data *callback_data =
        (test_provizio_radar_entities_callback_data *)malloc(sizeof(test_provizio_radar_entities_callback_data));
    TEST_ASSERT_NOT_EQUAL(NULL, callback_data);
    memset(callback_data, 0, sizeof(test_provizio_radar_entities_callback_data));

    provizio_radar_entities_api_context api_context;
    provizio_radar_entities_api_context_init(&test_provizio_radar_entities_callback, callback_data, &api_context);

    provizio_radar_entities_packet packet;
    TEST_ASSERT_EQUAL_INT32(0, provizio_test_create_entities_packet(&packet, frame_index, timestamp, radar_position_id,
                                                                    provizio_radar_range_medium, 0, 0, 0.0F));

    TEST_ASSERT_EQUAL_INT32(
        PROVIZIO_E_SKIPPED,
        provizio_handle_entities_packet(&api_context, &packet, provizio_radar_entities_packet_size(&packet.header)));
    TEST_ASSERT_EQUAL_INT32(0, callback_data->called_times);

    free(callback_data);
}

static void test_provizio_handle_radars_entities_packet_reuses_existing_context(void)
{
    const uint16_t radar_position_id = provizio_radar_position_front_right;
    const size_t num_contexts = 2;

    test_provizio_radar_entities_callback_data *callback_data =
        (test_provizio_radar_entities_callback_data *)malloc(sizeof(test_provizio_radar_entities_callback_data));
    TEST_ASSERT_NOT_EQUAL(NULL, callback_data);
    memset(callback_data, 0, sizeof(test_provizio_radar_entities_callback_data));

    provizio_radar_entities_api_context *contexts = (provizio_radar_entities_api_context *)malloc(
        sizeof(provizio_radar_entities_api_context) * num_contexts); // NOLINT: intentional heap allocation
    TEST_ASSERT_NOT_EQUAL(NULL, contexts);
    provizio_radar_entities_api_contexts_init(&test_provizio_radar_entities_callback, callback_data, contexts,
                                              num_contexts);

    TEST_ASSERT_EQUAL_INT32(0, provizio_radar_entities_api_context_assign(&contexts[0], radar_position_id));

    provizio_radar_entities_packet packet;
    TEST_ASSERT_EQUAL_INT32(0, provizio_test_create_entities_packet(&packet, 5U, 6U, radar_position_id,
                                                                    provizio_radar_range_short, 1, 1, 0.0F));

    TEST_ASSERT_EQUAL_INT32(
        0, provizio_handle_radars_entities_packet(contexts, num_contexts, &packet,
                                                  provizio_radar_entities_packet_size(&packet.header)));
    TEST_ASSERT_EQUAL_INT32(1, callback_data->called_times);
    TEST_ASSERT_EQUAL_UINT16(radar_position_id, callback_data->last_entities_frames[0].radar_position_id);

    free(contexts);
    free(callback_data);
}

static void test_provizio_handle_radars_entities_packet_out_of_contexts(void)
{
    const uint16_t radar_position_id = provizio_radar_position_front_left;
    const uint16_t unexpected_radar_position_id = provizio_radar_position_rear_left;
    const size_t num_contexts = 1;

    test_provizio_radar_entities_callback_data *callback_data =
        (test_provizio_radar_entities_callback_data *)malloc(sizeof(test_provizio_radar_entities_callback_data));
    TEST_ASSERT_NOT_EQUAL(NULL, callback_data);
    memset(callback_data, 0, sizeof(test_provizio_radar_entities_callback_data));

    provizio_radar_entities_api_context *contexts = (provizio_radar_entities_api_context *)malloc(
        sizeof(provizio_radar_entities_api_context) * num_contexts); // NOLINT: intentional heap allocation
    TEST_ASSERT_NOT_EQUAL(NULL, contexts);
    provizio_radar_entities_api_contexts_init(&test_provizio_radar_entities_callback, callback_data, contexts,
                                              num_contexts);

    TEST_ASSERT_EQUAL_INT32(0, provizio_radar_entities_api_context_assign(&contexts[0], radar_position_id));

    provizio_radar_entities_packet packet;
    TEST_ASSERT_EQUAL_INT32(0, provizio_test_create_entities_packet(&packet, 100U, 200U, unexpected_radar_position_id,
                                                                    provizio_radar_range_medium, 1, 1, 0.0F));

    provizio_set_on_error(&test_provizio_on_error);
    TEST_ASSERT_EQUAL_INT32(PROVIZIO_E_OUT_OF_CONTEXTS,
                            provizio_handle_radars_entities_packet(
                                contexts, num_contexts, &packet, provizio_radar_entities_packet_size(&packet.header)));
    TEST_ASSERT_EQUAL_STRING("provizio_get_radar_entities_api_context_by_position_id: Out of available contexts",
                             provizio_test_error);
    provizio_set_on_error(NULL);

    free(contexts);
    free(callback_data);
}

static void test_provizio_test_next_value_handles_nonpositive_range(void)
{
    TEST_ASSERT_FLOAT_WITHIN(
        provizio_test_entities_helper_tolerance, provizio_test_entities_helper_min_value,
        provizio_test_next_value(provizio_test_entities_offset_step, provizio_test_entities_helper_min_value,
                                 provizio_test_entities_helper_min_value, provizio_test_entities_offset_step));

    TEST_ASSERT_FLOAT_WITHIN(
        provizio_test_entities_helper_tolerance, provizio_test_entities_helper_inverted_min_value,
        provizio_test_next_value(provizio_test_entities_zero, provizio_test_entities_helper_inverted_min_value,
                                 provizio_test_entities_helper_min_value, provizio_test_entities_offset_step));
}

static void test_provizio_radar_entities_api_context_assign(void)
{
    const uint32_t frame_index = 5;
    const uint64_t timestamp = 10;
    const uint16_t radar_position_id = provizio_radar_position_front_left;
    const uint16_t num_entities = 3;

    provizio_radar_entities_api_context api_context;
    provizio_radar_entities_api_context_init(NULL, NULL, &api_context);

    TEST_ASSERT_EQUAL_INT32(0, provizio_radar_entities_api_context_assign(&api_context, radar_position_id));

    provizio_radar_entities_packet packet;
    TEST_ASSERT_EQUAL_INT32(0, provizio_test_create_entities_packet(&packet, frame_index, timestamp, radar_position_id,
                                                                    provizio_radar_range_medium, num_entities,
                                                                    num_entities - 1, 0.0F));

    TEST_ASSERT_EQUAL_INT32(
        0, provizio_handle_entities_packet(&api_context, &packet, provizio_radar_entities_packet_size(&packet.header)));

    provizio_set_protocol_field_uint16_t(&packet.header.radar_position_id, radar_position_id + 1);
    TEST_ASSERT_EQUAL_INT32(
        PROVIZIO_E_SKIPPED,
        provizio_handle_entities_packet(&api_context, &packet, provizio_radar_entities_packet_size(&packet.header)));

    TEST_ASSERT_EQUAL_INT32(0, provizio_radar_entities_api_context_assign(&api_context, radar_position_id));

    provizio_set_on_error(&test_provizio_on_error);
    TEST_ASSERT_EQUAL_INT32(PROVIZIO_E_NOT_SUPPORTED,
                            provizio_radar_entities_api_context_assign(&api_context, radar_position_id + 1));
    TEST_ASSERT_EQUAL_STRING("provizio_radar_entities_api_context_assign: already assigned", provizio_test_error);

    TEST_ASSERT_EQUAL_INT32(PROVIZIO_E_ARGUMENT,
                            provizio_radar_entities_api_context_assign(&api_context, provizio_radar_position_unknown));
    TEST_ASSERT_EQUAL_STRING(
        "provizio_radar_entities_api_context_assign: can't assign to provizio_radar_position_unknown",
        provizio_test_error);
    provizio_set_on_error(NULL);
}

static void test_provizio_handle_radars_entities_packet_bad_packet(void)
{
    provizio_radar_entities_packet bad_packet;
    memset(&bad_packet, 0, sizeof(bad_packet));

    provizio_set_on_error(&test_provizio_on_error);
    TEST_ASSERT_EQUAL_INT32(
        PROVIZIO_E_PROTOCOL,
        provizio_handle_radars_entities_packet(NULL, 0, &bad_packet, sizeof(bad_packet.header.protocol_header) - 1));
    TEST_ASSERT_EQUAL_STRING("provizio_check_radar_entities_packet: insufficient packet_size", provizio_test_error);
    provizio_set_on_error(NULL);
}

static void test_provizio_handle_possible_radar_entities_packet_wrong_packet_size(void)
{
    provizio_radar_entities_packet bad_packet;
    memset(&bad_packet, 0, sizeof(bad_packet));

    TEST_ASSERT_EQUAL_INT32(PROVIZIO_E_SKIPPED,
                            provizio_handle_possible_radar_entities_packet(
                                NULL, &bad_packet, sizeof(provizio_radar_entities_packet_header) - 1));
}

static void test_provizio_handle_possible_radar_entities_packet_wrong_packet_type(void)
{
    provizio_radar_entities_packet bad_packet;
    memset(&bad_packet, 0, sizeof(bad_packet));

    provizio_set_protocol_field_uint16_t(&bad_packet.header.protocol_header.packet_type,
                                         PROVIZIO__RADAR_API_ENTITIES_PACKET_TYPE + 1);
    TEST_ASSERT_EQUAL_INT32(PROVIZIO_E_SKIPPED, provizio_handle_possible_radar_entities_packet(
                                                    NULL, &bad_packet, sizeof(bad_packet.header)));
}

static void test_provizio_handle_possible_radar_entities_packet_wrong_protocol_version(void)
{
    provizio_radar_entities_packet bad_packet;
    memset(&bad_packet, 0, sizeof(bad_packet));

    provizio_set_protocol_field_uint16_t(&bad_packet.header.protocol_header.packet_type,
                                         PROVIZIO__RADAR_API_ENTITIES_PACKET_TYPE);
    provizio_set_protocol_field_uint16_t(&bad_packet.header.protocol_header.protocol_version,
                                         PROVIZIO__RADAR_API_ENTITY_PROTOCOL_VERSION + 1);

    TEST_ASSERT_EQUAL_INT32(PROVIZIO_E_PROTOCOL, provizio_handle_possible_radar_entities_packet(
                                                     NULL, &bad_packet, sizeof(bad_packet.header)));
}

static void test_provizio_handle_possible_radar_entities_packet_ok(void)
{
    const uint16_t num_entities = 6;

    test_provizio_radar_entities_callback_data *callback_data =
        (test_provizio_radar_entities_callback_data *)malloc(sizeof(test_provizio_radar_entities_callback_data));
    memset(callback_data, 0, sizeof(test_provizio_radar_entities_callback_data));

    provizio_radar_entities_api_context api_context;
    provizio_radar_entities_api_context_init(&test_provizio_radar_entities_callback, callback_data, &api_context);

    provizio_radar_entities_packet packet;
    TEST_ASSERT_EQUAL_INT32(0, provizio_test_create_entities_packet(&packet, 10, 20, provizio_radar_position_rear_left,
                                                                    provizio_radar_range_long, num_entities,
                                                                    num_entities, 0.0F));

    TEST_ASSERT_EQUAL_INT32(0, provizio_handle_possible_radar_entities_packet(
                                   &api_context, &packet, provizio_radar_entities_packet_size(&packet.header)));

    free(callback_data);
}

static void test_provizio_handle_possible_radars_entities_packet_ok(void)
{
    const uint16_t radar_position_ids[2] = {provizio_radar_position_rear_left, provizio_radar_position_rear_right};
    const uint16_t num_entities = 5;
    const size_t num_contexts = sizeof(radar_position_ids) / sizeof(radar_position_ids[0]);

    provizio_radar_entities_api_context *contexts =
        (provizio_radar_entities_api_context *)malloc(sizeof(provizio_radar_entities_api_context) * num_contexts);
    TEST_ASSERT_NOT_EQUAL(NULL, contexts);
    test_provizio_radar_entities_callback_data *callback_data =
        (test_provizio_radar_entities_callback_data *)malloc(sizeof(test_provizio_radar_entities_callback_data));
    memset(callback_data, 0, sizeof(test_provizio_radar_entities_callback_data));
    provizio_radar_entities_api_contexts_init(&test_provizio_radar_entities_callback, callback_data, contexts,
                                              num_contexts);
    TEST_ASSERT_NOT_EQUAL(NULL, contexts[0].callback);

    for (size_t i = 0; i < num_contexts; ++i)
    {
        provizio_radar_entities_packet packet;
        TEST_ASSERT_EQUAL_INT32(0, provizio_test_create_entities_packet(&packet, 10, 20, radar_position_ids[i],
                                                                        provizio_radar_range_short, num_entities,
                                                                        num_entities, (float)i));

        TEST_ASSERT_EQUAL_INT32(
            0, provizio_handle_possible_radars_entities_packet(contexts, num_contexts, &packet,
                                                               provizio_radar_entities_packet_size(&packet.header)));
    }

    free(contexts);
    free(callback_data);
}

static void test_provizio_handle_entities_packet_frame_indices_overflow(void)
{
    const uint16_t radar_position_id = provizio_radar_position_rear_left;
    const uint32_t frame_indices[3] = {0xfffffffeU, 0xffffffffU, 0};
    const uint16_t num_entities = 6;

    test_provizio_radar_entities_callback_data *callback_data =
        (test_provizio_radar_entities_callback_data *)malloc(sizeof(test_provizio_radar_entities_callback_data));
    memset(callback_data, 0, sizeof(test_provizio_radar_entities_callback_data));

    provizio_radar_entities_api_context api_context;
    provizio_radar_entities_api_context_init(&test_provizio_radar_entities_callback, callback_data, &api_context);

    provizio_radar_entities_packet packet;
    TEST_ASSERT_EQUAL_INT32(0, provizio_test_create_entities_packet(&packet, frame_indices[0], 1, radar_position_id,
                                                                    provizio_radar_range_medium, num_entities,
                                                                    num_entities, 0.0F));
    TEST_ASSERT_EQUAL_INT32(
        0, provizio_handle_entities_packet(&api_context, &packet, provizio_radar_entities_packet_size(&packet.header)));

    TEST_ASSERT_EQUAL_INT32(0, provizio_test_create_entities_packet(
                                   &packet, frame_indices[1], 2, radar_position_id, provizio_radar_range_medium,
                                   num_entities, num_entities - 1, provizio_test_entities_offset_step));
    TEST_ASSERT_EQUAL_INT32(
        0, provizio_handle_entities_packet(&api_context, &packet, provizio_radar_entities_packet_size(&packet.header)));

    provizio_set_on_warning(&test_provizio_on_warning);
    TEST_ASSERT_EQUAL_INT32(
        0, provizio_test_create_entities_packet(
               &packet, frame_indices[2], 3, radar_position_id, provizio_radar_range_medium, num_entities, num_entities,
               provizio_test_entities_offset_step * provizio_test_entities_reset_offset_multiplier));
    TEST_ASSERT_EQUAL_INT32(
        0, provizio_handle_entities_packet(&api_context, &packet, provizio_radar_entities_packet_size(&packet.header)));
    TEST_ASSERT_EQUAL_STRING(
        "provizio_get_entities_frame_being_received: frame indices overflow detected - resetting API state",
        provizio_test_warning);
    provizio_set_on_warning(NULL);

    TEST_ASSERT_EQUAL_INT32(2, callback_data->called_times);
    TEST_ASSERT_EQUAL_UINT32(frame_indices[0], callback_data->last_entities_frames[1].frame_index);
    TEST_ASSERT_EQUAL_UINT32(frame_indices[2], callback_data->last_entities_frames[0].frame_index);

    free(callback_data);
}

static void test_provizio_handle_entities_packet_drop_obsolete_incomplete_frame(void)
{
    const uint16_t radar_position_id = provizio_radar_position_front_left;
    const uint32_t frame_indices[3] = {17, 18, 19};
    const uint16_t num_entities = 10;

    test_provizio_radar_entities_callback_data *callback_data =
        (test_provizio_radar_entities_callback_data *)malloc(sizeof(test_provizio_radar_entities_callback_data));
    memset(callback_data, 0, sizeof(test_provizio_radar_entities_callback_data));

    provizio_radar_entities_api_context api_context;
    provizio_radar_entities_api_context_init(&test_provizio_radar_entities_callback, callback_data, &api_context);

    provizio_radar_entities_packet packet;
    for (size_t i = 0; i < sizeof(frame_indices) / sizeof(frame_indices[0]); ++i)
    {
        TEST_ASSERT_EQUAL_INT32(0, provizio_test_create_entities_packet(&packet, frame_indices[i], (uint64_t)i,
                                                                        radar_position_id, provizio_radar_range_medium,
                                                                        num_entities, num_entities - 1, (float)i));
        TEST_ASSERT_EQUAL_INT32(0, provizio_handle_entities_packet(
                                       &api_context, &packet, provizio_radar_entities_packet_size(&packet.header)));
    }

    TEST_ASSERT_EQUAL_INT32(1, callback_data->called_times);
    TEST_ASSERT_EQUAL_UINT32(frame_indices[0], callback_data->last_entities_frames[0].frame_index);
    TEST_ASSERT_EQUAL_UINT16(num_entities, callback_data->last_entities_frames[0].num_entities_expected);
    TEST_ASSERT_EQUAL_UINT16(num_entities - 1, callback_data->last_entities_frames[0].num_entities_received);

    free(callback_data);
}

static void test_provizio_handle_entities_packet_too_many_entities(void)
{
    const uint16_t radar_position_id = provizio_radar_position_front_center;
    const uint16_t num_entities = 6;

    provizio_radar_entities_api_context api_context;
    provizio_radar_entities_api_context_init(NULL, NULL, &api_context);

    provizio_radar_entities_packet packet;
    TEST_ASSERT_EQUAL_INT32(0, provizio_test_create_entities_packet(&packet, 100, 200, radar_position_id,
                                                                    provizio_radar_range_short, num_entities,
                                                                    num_entities - 1, 0.0F));
    TEST_ASSERT_EQUAL_INT32(
        0, provizio_handle_entities_packet(&api_context, &packet, provizio_radar_entities_packet_size(&packet.header)));

    TEST_ASSERT_EQUAL_INT32(0, provizio_test_create_entities_packet(&packet, 100, 200, radar_position_id,
                                                                    provizio_radar_range_short, num_entities,
                                                                    num_entities, provizio_test_entities_offset_step));

    provizio_set_on_error(&test_provizio_on_error);
    provizio_test_error[0] = '\0';
    TEST_ASSERT_EQUAL_INT32(
        PROVIZIO_E_PROTOCOL,
        provizio_handle_entities_packet(&api_context, &packet, provizio_radar_entities_packet_size(&packet.header)));
    const char *expected_message = "provizio_check_for_too_many_entities: Too many entities received"
#ifndef PROVIZIO__AVOID_PACKETS_DUPLICATION
                                   ", consider enabling AVOID_PACKETS_DUPLICATION option"
#endif
        ;
    TEST_ASSERT_EQUAL_STRING(expected_message, provizio_test_error);
    provizio_set_on_error(NULL);
}

// Frame index restart tests
static const uint64_t provizio_test_restart_base_timestamp = 1700000000000000000ULL; // Nanoseconds since Unix Epoch
static const uint64_t provizio_test_restart_frame_period = 50000000ULL;              // 50ms
static const uint16_t provizio_test_restart_radar_position_id = provizio_radar_position_front_center;
static const uint16_t provizio_test_restart_total_entities = 16;
static const uint16_t provizio_test_restart_entities_in_packet = 8;
static const uint16_t provizio_test_restart_entities_in_small_frame = 4;

static const char *const provizio_test_restart_warning =
    "provizio_get_entities_frame_being_received: frame index restart detected - returning any incomplete entities "
    "frames received before it";

// Timestamp of a frame captured frame_number frames after the test started
static uint64_t test_restart_timestamp(const uint32_t frame_number)
{
    return provizio_test_restart_base_timestamp + ((uint64_t)frame_number * provizio_test_restart_frame_period);
}

// Handles a single entities packet, made unique (by its entities offset) so it's never dropped as duplicated
static int32_t test_restart_handle_packet(provizio_radar_entities_api_context *api_context, const uint32_t frame_index,
                                          const uint64_t timestamp, const uint16_t total_entities_in_frame,
                                          const uint16_t num_entities_in_packet, const uint32_t packet_number)
{
    provizio_radar_entities_packet packet;
    TEST_ASSERT_EQUAL_INT32(0, provizio_test_create_entities_packet(
                                   &packet, frame_index, timestamp, provizio_test_restart_radar_position_id,
                                   provizio_radar_range_medium, total_entities_in_frame, num_entities_in_packet,
                                   provizio_test_entities_offset_step * (float)packet_number));

    return provizio_handle_entities_packet(api_context, &packet, provizio_radar_entities_packet_size(&packet.header));
}

// Handles the first half of a 2-packets frame, i.e. as if the second packet got lost
static int32_t test_restart_handle_half_frame(provizio_radar_entities_api_context *api_context,
                                              const uint32_t frame_index, const uint64_t timestamp,
                                              const uint32_t packet_number)
{
    return test_restart_handle_packet(api_context, frame_index, timestamp, provizio_test_restart_total_entities,
                                      provizio_test_restart_entities_in_packet, packet_number);
}

// Handles a complete single-packet frame
static int32_t test_restart_handle_small_frame(provizio_radar_entities_api_context *api_context,
                                               const uint32_t frame_index, const uint64_t timestamp,
                                               const uint32_t packet_number)
{
    return test_restart_handle_packet(api_context, frame_index, timestamp,
                                      provizio_test_restart_entities_in_small_frame,
                                      provizio_test_restart_entities_in_small_frame, packet_number);
}

static void test_restart_assert_entities_frame(const provizio_radar_entities_frame *entities_frame,
                                               const uint32_t frame_index, const uint64_t timestamp,
                                               const uint16_t num_entities_expected,
                                               const uint16_t num_entities_received)
{
    TEST_ASSERT_EQUAL_UINT32(frame_index, entities_frame->frame_index);
    TEST_ASSERT_EQUAL_UINT64(timestamp, entities_frame->timestamp);
    TEST_ASSERT_EQUAL_UINT16(num_entities_expected, entities_frame->num_entities_expected);
    TEST_ASSERT_EQUAL_UINT16(num_entities_received, entities_frame->num_entities_received);
}

static test_provizio_radar_entities_callback_data *test_restart_init(provizio_radar_entities_api_context *api_context)
{
    test_provizio_radar_entities_callback_data *callback_data =
        (test_provizio_radar_entities_callback_data *)malloc(sizeof(test_provizio_radar_entities_callback_data));
    TEST_ASSERT_NOT_EQUAL(NULL, callback_data);
    memset(callback_data, 0, sizeof(test_provizio_radar_entities_callback_data));
    provizio_radar_entities_api_context_init(&test_provizio_radar_entities_callback, callback_data, api_context);

    provizio_set_on_warning(&test_provizio_on_warning);
    provizio_test_warning[0] = '\0';

    return callback_data;
}

static void test_restart_finish(test_provizio_radar_entities_callback_data *callback_data)
{
    provizio_set_on_warning(NULL);
    free(callback_data);
}

static void test_provizio_handle_entities_packet_frame_index_restart_two_incomplete(void)
{
    // A radar has been running for a while, and a packet of each of its last 2 frames got lost. Then it restarts its
    // frame index (e.g. on switching range mode).
    const uint32_t last_frames_before_restart[2] = {5000, 5001};
    const uint32_t num_frames_after_restart = 50;

    provizio_radar_entities_api_context api_context;
    test_provizio_radar_entities_callback_data *callback_data = test_restart_init(&api_context);

    uint32_t frame_number = 0;
    for (size_t i = 0; i < 2; ++i)
    {
        TEST_ASSERT_EQUAL_INT32(0, test_restart_handle_half_frame(&api_context, last_frames_before_restart[i],
                                                                  test_restart_timestamp(frame_number), frame_number));
        ++frame_number;
    }
    TEST_ASSERT_EQUAL_INT32(0, callback_data->called_times);
    TEST_ASSERT_EQUAL_STRING("", provizio_test_warning);

    // The first frame after the restart: both incomplete entities frames get returned, older first, followed by it
    TEST_ASSERT_EQUAL_INT32(
        0, test_restart_handle_small_frame(&api_context, 0, test_restart_timestamp(frame_number), frame_number));
    TEST_ASSERT_EQUAL_STRING(provizio_test_restart_warning, provizio_test_warning);
    TEST_ASSERT_EQUAL_INT32(3, callback_data->called_times);
    test_restart_assert_entities_frame(&callback_data->last_entities_frames[2], last_frames_before_restart[0],
                                       test_restart_timestamp(0), provizio_test_restart_total_entities,
                                       provizio_test_restart_entities_in_packet);
    test_restart_assert_entities_frame(&callback_data->last_entities_frames[1], last_frames_before_restart[1],
                                       test_restart_timestamp(1), provizio_test_restart_total_entities,
                                       provizio_test_restart_entities_in_packet);
    test_restart_assert_entities_frame(&callback_data->last_entities_frames[0], 0, test_restart_timestamp(frame_number),
                                       provizio_test_restart_entities_in_small_frame,
                                       provizio_test_restart_entities_in_small_frame);
    ++frame_number;

    // All the following frames get delivered as well, and the restart is not detected again
    provizio_test_warning[0] = '\0';
    for (uint32_t frame_index = 1; frame_index < num_frames_after_restart; ++frame_index)
    {
        TEST_ASSERT_EQUAL_INT32(0, test_restart_handle_small_frame(&api_context, frame_index,
                                                                   test_restart_timestamp(frame_number), frame_number));
        test_restart_assert_entities_frame(
            &callback_data->last_entities_frames[0], frame_index, test_restart_timestamp(frame_number),
            provizio_test_restart_entities_in_small_frame, provizio_test_restart_entities_in_small_frame);
        ++frame_number;
    }
    TEST_ASSERT_EQUAL_INT32(2 + (int32_t)num_frames_after_restart, callback_data->called_times);
    TEST_ASSERT_EQUAL_STRING("", provizio_test_warning);

    test_restart_finish(callback_data);
}

static void test_provizio_handle_entities_packet_frame_index_restart_one_incomplete(void)
{
    // A radar runs for a few frames, the last of them incomplete, then restarts its frame index. Post-restart frames
    // must neither be skipped, nor be merged into the incomplete entities frame of the same frame_index.
    const uint32_t incomplete_frame_index = 7;
    const uint32_t num_frames_after_restart = 10;

    provizio_radar_entities_api_context api_context;
    test_provizio_radar_entities_callback_data *callback_data = test_restart_init(&api_context);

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

    // The first frame after the restart: the incomplete entities frame gets returned first
    TEST_ASSERT_EQUAL_INT32(
        0, test_restart_handle_small_frame(&api_context, 0, test_restart_timestamp(frame_number), frame_number));
    TEST_ASSERT_EQUAL_STRING(provizio_test_restart_warning, provizio_test_warning);
    TEST_ASSERT_EQUAL_INT32((int32_t)incomplete_frame_index + 2, callback_data->called_times);
    test_restart_assert_entities_frame(&callback_data->last_entities_frames[1], incomplete_frame_index,
                                       incomplete_frame_timestamp, provizio_test_restart_total_entities,
                                       provizio_test_restart_entities_in_packet);
    test_restart_assert_entities_frame(&callback_data->last_entities_frames[0], 0, test_restart_timestamp(frame_number),
                                       provizio_test_restart_entities_in_small_frame,
                                       provizio_test_restart_entities_in_small_frame);
    ++frame_number;

    // All the following frames, including the one with the same frame_index as the incomplete one, are delivered
    // complete and on their own
    for (uint32_t frame_index = 1; frame_index < num_frames_after_restart; ++frame_index)
    {
        TEST_ASSERT_EQUAL_INT32(0, test_restart_handle_small_frame(&api_context, frame_index,
                                                                   test_restart_timestamp(frame_number), frame_number));
        test_restart_assert_entities_frame(
            &callback_data->last_entities_frames[0], frame_index, test_restart_timestamp(frame_number),
            provizio_test_restart_entities_in_small_frame, provizio_test_restart_entities_in_small_frame);
        ++frame_number;
    }
    TEST_ASSERT_EQUAL_INT32((int32_t)(incomplete_frame_index + 1 + num_frames_after_restart),
                            callback_data->called_times);

    test_restart_finish(callback_data);
}

static void test_provizio_handle_entities_packet_frame_index_restart_after_few_frames(void)
{
    // A radar restarts its frame index after just a few frames, the last 2 of them incomplete, so the frame index
    // drops by a few frames only (i.e. as could a late packet), but the timestamp tells it's a restart
    const uint32_t incomplete_frame_indices[2] = {2, 3};
    const uint32_t num_frames_after_restart = 6;

    provizio_radar_entities_api_context api_context;
    test_provizio_radar_entities_callback_data *callback_data = test_restart_init(&api_context);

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
        test_restart_assert_entities_frame(
            &callback_data->last_entities_frames[0], frame_index, test_restart_timestamp(frame_number),
            provizio_test_restart_entities_in_small_frame, provizio_test_restart_entities_in_small_frame);
        if (frame_index == 0)
        {
            TEST_ASSERT_EQUAL_STRING(provizio_test_restart_warning, provizio_test_warning);
            TEST_ASSERT_EQUAL_UINT32(incomplete_frame_indices[0], callback_data->last_entities_frames[2].frame_index);
            TEST_ASSERT_EQUAL_UINT32(incomplete_frame_indices[1], callback_data->last_entities_frames[1].frame_index);
            TEST_ASSERT_EQUAL_UINT16(provizio_test_restart_entities_in_packet,
                                     callback_data->last_entities_frames[1].num_entities_received);
            provizio_test_warning[0] = '\0';
        }
        ++frame_number;
    }
    TEST_ASSERT_EQUAL_INT32((int32_t)(incomplete_frame_indices[0] + 2 + num_frames_after_restart),
                            callback_data->called_times);
    TEST_ASSERT_EQUAL_STRING("", provizio_test_warning);

    test_restart_finish(callback_data);
}

static void test_provizio_handle_entities_packet_late_packets_are_not_restart(void)
{
    // Packets of older frames arriving late (reordered) must keep being handled as before, i.e. not as a restart
    const uint32_t frame_indices[4] = {9, 10, 11, 12};

    provizio_radar_entities_api_context api_context;
    test_provizio_radar_entities_callback_data *callback_data = test_restart_init(&api_context);

    // The first halves of frames 10 and 11
    TEST_ASSERT_EQUAL_INT32(
        0, test_restart_handle_half_frame(&api_context, frame_indices[1], test_restart_timestamp(frame_indices[1]), 0));
    TEST_ASSERT_EQUAL_INT32(
        0, test_restart_handle_half_frame(&api_context, frame_indices[2], test_restart_timestamp(frame_indices[2]), 1));

    // The second half of frame 10 arrives late, and completes it
    TEST_ASSERT_EQUAL_INT32(
        0, test_restart_handle_half_frame(&api_context, frame_indices[1], test_restart_timestamp(frame_indices[1]), 2));
    TEST_ASSERT_EQUAL_INT32(1, callback_data->called_times);
    test_restart_assert_entities_frame(&callback_data->last_entities_frames[0], frame_indices[1],
                                       test_restart_timestamp(frame_indices[1]), provizio_test_restart_total_entities,
                                       provizio_test_restart_total_entities);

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
    test_restart_assert_entities_frame(&callback_data->last_entities_frames[1], frame_indices[2],
                                       test_restart_timestamp(frame_indices[2]), provizio_test_restart_total_entities,
                                       provizio_test_restart_total_entities);
    test_restart_assert_entities_frame(&callback_data->last_entities_frames[0], frame_indices[3],
                                       test_restart_timestamp(frame_indices[3]), provizio_test_restart_total_entities,
                                       provizio_test_restart_total_entities);

    TEST_ASSERT_EQUAL_STRING("", provizio_test_warning);

    test_restart_finish(callback_data);
}

static void test_provizio_handle_entities_packet_frame_index_restart_threshold(void)
{
    // A radar restarting its clock along with its frame index: timestamps after the restart are older, so only the
    // frame index drop exceeding PROVIZIO__RADAR_API_FRAME_INDEX_RESTART_THRESHOLD tells it's a restart
    const uint32_t incomplete_frame_indices[2] = {PROVIZIO__RADAR_API_FRAME_INDEX_RESTART_THRESHOLD + 36,
                                                  PROVIZIO__RADAR_API_FRAME_INDEX_RESTART_THRESHOLD + 37};
    const uint32_t not_a_restart_frame_index =
        incomplete_frame_indices[1] - PROVIZIO__RADAR_API_FRAME_INDEX_RESTART_THRESHOLD;
    const uint32_t restart_frame_index = not_a_restart_frame_index - 1;

    provizio_radar_entities_api_context api_context;
    test_provizio_radar_entities_callback_data *callback_data = test_restart_init(&api_context);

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
    TEST_ASSERT_EQUAL_UINT32(incomplete_frame_indices[0], callback_data->last_entities_frames[2].frame_index);
    TEST_ASSERT_EQUAL_UINT32(incomplete_frame_indices[1], callback_data->last_entities_frames[1].frame_index);
    test_restart_assert_entities_frame(&callback_data->last_entities_frames[0], restart_frame_index, 0,
                                       provizio_test_restart_entities_in_small_frame,
                                       provizio_test_restart_entities_in_small_frame);

    // The following frames are delivered as usual
    TEST_ASSERT_EQUAL_INT32(0, test_restart_handle_small_frame(&api_context, restart_frame_index + 1, 1, 4));
    TEST_ASSERT_EQUAL_INT32(4, callback_data->called_times);
    TEST_ASSERT_EQUAL_UINT32(restart_frame_index + 1, callback_data->last_entities_frames[0].frame_index);

    test_restart_finish(callback_data);
}

static void test_provizio_handle_entities_packet_frame_index_restart_same_frame_index(void)
{
    // A radar restarts its frame index while its very first frame, incomplete, is still being received. The first frame
    // after the restart has the same frame_index, but it's another frame, as its timestamp tells, so it must not be
    // merged into the incomplete entities frame
    const uint32_t frame_index = 0;

    provizio_radar_entities_api_context api_context;
    test_provizio_radar_entities_callback_data *callback_data = test_restart_init(&api_context);

    TEST_ASSERT_EQUAL_INT32(0, test_restart_handle_half_frame(&api_context, frame_index, test_restart_timestamp(0), 0));
    TEST_ASSERT_EQUAL_INT32(0, callback_data->called_times);

    // The first frame after the restart: the incomplete entities frame gets returned first
    TEST_ASSERT_EQUAL_INT32(0,
                            test_restart_handle_small_frame(&api_context, frame_index, test_restart_timestamp(1), 1));
    TEST_ASSERT_EQUAL_STRING(provizio_test_restart_warning, provizio_test_warning);
    TEST_ASSERT_EQUAL_INT32(2, callback_data->called_times);
    test_restart_assert_entities_frame(&callback_data->last_entities_frames[1], frame_index, test_restart_timestamp(0),
                                       provizio_test_restart_total_entities, provizio_test_restart_entities_in_packet);
    test_restart_assert_entities_frame(&callback_data->last_entities_frames[0], frame_index, test_restart_timestamp(1),
                                       provizio_test_restart_entities_in_small_frame,
                                       provizio_test_restart_entities_in_small_frame);

    test_restart_finish(callback_data);
}

static void test_provizio_handle_entities_packet_frame_index_restart_clock_reset_few_frames(void)
{
    // A radar restarting its clock along with its frame index after just a few frames, i.e. with neither the timestamp
    // nor the frame index drop telling it's a restart. Until the frame index after the restart reaches the one of a
    // entities frame still being received, its frames can't be told apart from late packets, and get skipped as such.
    // Then, as its timestamp differs, it's recognized as another frame, i.e. a restart, rather than merged into it.
    const uint32_t incomplete_frame_indices[2] = {5, 6};
    const uint64_t clock_reset_timestamp = 1000000000ULL; // 1s since the Unix Epoch

    provizio_radar_entities_api_context api_context;
    test_provizio_radar_entities_callback_data *callback_data = test_restart_init(&api_context);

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

    // Both incomplete entities frames get returned, older first, followed by the new frame with the same frame_index
    const uint64_t timestamp = clock_reset_timestamp + ((uint64_t)frame_index * provizio_test_restart_frame_period);
    TEST_ASSERT_EQUAL_INT32(0, test_restart_handle_small_frame(&api_context, frame_index, timestamp, 2 + frame_index));
    TEST_ASSERT_EQUAL_STRING(provizio_test_restart_warning, provizio_test_warning);
    TEST_ASSERT_EQUAL_INT32(3, callback_data->called_times);
    test_restart_assert_entities_frame(&callback_data->last_entities_frames[2], incomplete_frame_indices[0],
                                       test_restart_timestamp(incomplete_frame_indices[0]),
                                       provizio_test_restart_total_entities, provizio_test_restart_entities_in_packet);
    test_restart_assert_entities_frame(&callback_data->last_entities_frames[1], incomplete_frame_indices[1],
                                       test_restart_timestamp(incomplete_frame_indices[1]),
                                       provizio_test_restart_total_entities, provizio_test_restart_entities_in_packet);
    test_restart_assert_entities_frame(&callback_data->last_entities_frames[0], frame_index, timestamp,
                                       provizio_test_restart_entities_in_small_frame,
                                       provizio_test_restart_entities_in_small_frame);

    // The following frames are delivered as usual, including the one with the same frame_index as the other
    // incomplete entities frame
    ++frame_index;
    TEST_ASSERT_EQUAL_INT32(0, test_restart_handle_small_frame(&api_context, frame_index,
                                                               timestamp + provizio_test_restart_frame_period,
                                                               2 + frame_index));
    TEST_ASSERT_EQUAL_INT32(4, callback_data->called_times);
    test_restart_assert_entities_frame(
        &callback_data->last_entities_frames[0], frame_index, timestamp + provizio_test_restart_frame_period,
        provizio_test_restart_entities_in_small_frame, provizio_test_restart_entities_in_small_frame);

    test_restart_finish(callback_data);
}

static void test_provizio_handle_entities_packet_late_packets_with_placeholder_timestamps_are_not_restart(void)
{
    // A radar not filling timestamps in (i.e. all of them are 0): late packets of older frames still must not be taken
    // for a restart
    const uint32_t frame_indices[2] = {10, 11};

    provizio_radar_entities_api_context api_context;
    test_provizio_radar_entities_callback_data *callback_data = test_restart_init(&api_context);

    TEST_ASSERT_EQUAL_INT32(0, test_restart_handle_half_frame(&api_context, frame_indices[0], 0, 0));
    TEST_ASSERT_EQUAL_INT32(0, test_restart_handle_half_frame(&api_context, frame_indices[1], 0, 1));

    // The second half of frame 10 arrives late, and completes it
    TEST_ASSERT_EQUAL_INT32(0, test_restart_handle_half_frame(&api_context, frame_indices[0], 0, 2));
    TEST_ASSERT_EQUAL_INT32(1, callback_data->called_times);
    test_restart_assert_entities_frame(&callback_data->last_entities_frames[0], frame_indices[0], 0,
                                       provizio_test_restart_total_entities, provizio_test_restart_total_entities);

    // So does the second half of frame 11
    TEST_ASSERT_EQUAL_INT32(0, test_restart_handle_half_frame(&api_context, frame_indices[1], 0, 3));
    TEST_ASSERT_EQUAL_INT32(2, callback_data->called_times);
    test_restart_assert_entities_frame(&callback_data->last_entities_frames[0], frame_indices[1], 0,
                                       provizio_test_restart_total_entities, provizio_test_restart_total_entities);

    TEST_ASSERT_EQUAL_STRING("", provizio_test_warning);

    test_restart_finish(callback_data);
}

static void test_provizio_handle_entities_packet_late_packet_between_frames_is_not_restart(void)
{
    // A late packet of a frame between the 2 being received is timestamped later than the older of them, but it's not
    // a restart, as it's still older than the newer of them
    const uint32_t frame_indices[3] = {9, 10, 12};

    provizio_radar_entities_api_context api_context;
    test_provizio_radar_entities_callback_data *callback_data = test_restart_init(&api_context);

    TEST_ASSERT_EQUAL_INT32(
        0, test_restart_handle_half_frame(&api_context, frame_indices[0], test_restart_timestamp(frame_indices[0]), 0));
    TEST_ASSERT_EQUAL_INT32(
        0, test_restart_handle_half_frame(&api_context, frame_indices[2], test_restart_timestamp(frame_indices[2]), 1));

    // The late packet of frame 10 evicts the older incomplete entities frame, as usual
    TEST_ASSERT_EQUAL_INT32(
        0, test_restart_handle_half_frame(&api_context, frame_indices[1], test_restart_timestamp(frame_indices[1]), 2));
    TEST_ASSERT_EQUAL_INT32(1, callback_data->called_times);
    test_restart_assert_entities_frame(&callback_data->last_entities_frames[0], frame_indices[0],
                                       test_restart_timestamp(frame_indices[0]), provizio_test_restart_total_entities,
                                       provizio_test_restart_entities_in_packet);

    // Frames 10 and 12 get completed as usual
    TEST_ASSERT_EQUAL_INT32(
        0, test_restart_handle_half_frame(&api_context, frame_indices[1], test_restart_timestamp(frame_indices[1]), 3));
    TEST_ASSERT_EQUAL_INT32(
        0, test_restart_handle_half_frame(&api_context, frame_indices[2], test_restart_timestamp(frame_indices[2]), 4));
    TEST_ASSERT_EQUAL_INT32(3, callback_data->called_times);
    test_restart_assert_entities_frame(&callback_data->last_entities_frames[1], frame_indices[1],
                                       test_restart_timestamp(frame_indices[1]), provizio_test_restart_total_entities,
                                       provizio_test_restart_total_entities);
    test_restart_assert_entities_frame(&callback_data->last_entities_frames[0], frame_indices[2],
                                       test_restart_timestamp(frame_indices[2]), provizio_test_restart_total_entities,
                                       provizio_test_restart_total_entities);

    TEST_ASSERT_EQUAL_STRING("", provizio_test_warning);

    test_restart_finish(callback_data);
}

static void test_provizio_handle_entities_packet_frame_index_restart_after_empty_frame(void)
{
    // An empty frame (with no entities) leaves no entities frame being received, so it must not make the packets
    // following a restart look like another restart
    const uint32_t incomplete_frame_index = 19;
    const uint32_t empty_frame_index = 20;

    provizio_radar_entities_api_context api_context;
    test_provizio_radar_entities_callback_data *callback_data = test_restart_init(&api_context);

    TEST_ASSERT_EQUAL_INT32(
        0, test_restart_handle_half_frame(&api_context, incomplete_frame_index, test_restart_timestamp(0), 0));
    TEST_ASSERT_EQUAL_INT32(PROVIZIO_E_SKIPPED, test_restart_handle_packet(&api_context, empty_frame_index,
                                                                           test_restart_timestamp(1), 0, 0, 1));
    TEST_ASSERT_EQUAL_INT32(0, callback_data->called_times);

    // The first half of the first frame after the restart: the incomplete entities frame gets returned
    TEST_ASSERT_EQUAL_INT32(0, test_restart_handle_half_frame(&api_context, 0, test_restart_timestamp(2), 2));
    TEST_ASSERT_EQUAL_STRING(provizio_test_restart_warning, provizio_test_warning);
    TEST_ASSERT_EQUAL_INT32(1, callback_data->called_times);
    test_restart_assert_entities_frame(&callback_data->last_entities_frames[0], incomplete_frame_index,
                                       test_restart_timestamp(0), provizio_test_restart_total_entities,
                                       provizio_test_restart_entities_in_packet);
    provizio_test_warning[0] = '\0';

    // Its second half completes it
    TEST_ASSERT_EQUAL_INT32(0, test_restart_handle_half_frame(&api_context, 0, test_restart_timestamp(2), 3));
    TEST_ASSERT_EQUAL_INT32(2, callback_data->called_times);
    test_restart_assert_entities_frame(&callback_data->last_entities_frames[0], 0, test_restart_timestamp(2),
                                       provizio_test_restart_total_entities, provizio_test_restart_total_entities);
    TEST_ASSERT_EQUAL_STRING("", provizio_test_warning);

    test_restart_finish(callback_data);
}

static void test_provizio_handle_entities_packet_frame_indices_overflow_two_incomplete(void)
{
    // Frame indices overflow is still handled by resetting the API state, i.e. dropping incomplete entities frames
    const uint32_t frame_indices_before_overflow[2] = {0xfffffffeU, 0xffffffffU};
    const uint32_t num_frames_after_overflow = 4;

    provizio_radar_entities_api_context api_context;
    test_provizio_radar_entities_callback_data *callback_data = test_restart_init(&api_context);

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
        test_restart_assert_entities_frame(
            &callback_data->last_entities_frames[0], frame_index, test_restart_timestamp(frame_number),
            provizio_test_restart_entities_in_small_frame, provizio_test_restart_entities_in_small_frame);
        if (frame_index == 0)
        {
            TEST_ASSERT_EQUAL_STRING(
                "provizio_get_entities_frame_being_received: frame indices overflow detected - resetting API state",
                provizio_test_warning);
        }
        ++frame_number;
    }
    TEST_ASSERT_EQUAL_INT32((int32_t)num_frames_after_overflow, callback_data->called_times);

    test_restart_finish(callback_data);
}

static void test_provizio_handle_entities_packet_frame_indices_overflow_other_radar(void)
{
    // A packet of another radar is skipped, so it must neither reset the API state on frame indices overflow, nor get
    // the context assigned to that radar
    const uint32_t frame_index_before_overflow = 0xfffffffeU;

    provizio_radar_entities_api_context api_context;
    test_provizio_radar_entities_callback_data *callback_data = test_restart_init(&api_context);

    TEST_ASSERT_EQUAL_INT32(
        0, test_restart_handle_half_frame(&api_context, frame_index_before_overflow, test_restart_timestamp(0), 0));

    provizio_radar_entities_packet packet;
    TEST_ASSERT_EQUAL_INT32(0, provizio_test_create_entities_packet(
                                   &packet, 0, test_restart_timestamp(1), provizio_radar_position_rear_center,
                                   provizio_radar_range_medium, provizio_test_restart_entities_in_small_frame,
                                   provizio_test_restart_entities_in_small_frame, 0.0F));
    TEST_ASSERT_EQUAL_INT32(
        PROVIZIO_E_SKIPPED,
        provizio_handle_entities_packet(&api_context, &packet, provizio_radar_entities_packet_size(&packet.header)));
    TEST_ASSERT_EQUAL_UINT16(provizio_test_restart_radar_position_id, api_context.radar_position_id);
    TEST_ASSERT_EQUAL_STRING("", provizio_test_warning);

    // The incomplete entities frame is still being received, so its second half completes it
    TEST_ASSERT_EQUAL_INT32(
        0, test_restart_handle_half_frame(&api_context, frame_index_before_overflow, test_restart_timestamp(0), 2));
    TEST_ASSERT_EQUAL_INT32(1, callback_data->called_times);
    test_restart_assert_entities_frame(&callback_data->last_entities_frames[0], frame_index_before_overflow,
                                       test_restart_timestamp(0), provizio_test_restart_total_entities,
                                       provizio_test_restart_total_entities);

    // While frame indices overflow of the radar itself still resets the API state, keeping the context assigned to it
    TEST_ASSERT_EQUAL_INT32(0, test_restart_handle_small_frame(&api_context, 0, test_restart_timestamp(2), 3));
    TEST_ASSERT_EQUAL_STRING(
        "provizio_get_entities_frame_being_received: frame indices overflow detected - resetting API state",
        provizio_test_warning);
    TEST_ASSERT_EQUAL_UINT16(provizio_test_restart_radar_position_id, api_context.radar_position_id);
    TEST_ASSERT_EQUAL_INT32(2, callback_data->called_times);
    TEST_ASSERT_EQUAL_UINT32(0, callback_data->last_entities_frames[0].frame_index);

    test_restart_finish(callback_data);
}

int provizio_run_test_radar_entities(void)
{
    memset(provizio_test_warning, 0, sizeof(provizio_test_warning));
    memset(provizio_test_error, 0, sizeof(provizio_test_error));

    UNITY_BEGIN();

    RUN_TEST(test_provizio_radar_entities_packet_size);
    RUN_TEST(test_provizio_check_radar_entities_packet);
    RUN_TEST(test_provizio_handle_entities_packet_warnings);
    RUN_TEST(test_provizio_radar_entities_api_context_assign);
    RUN_TEST(test_provizio_handle_radars_entities_packet_bad_packet);
    RUN_TEST(test_provizio_handle_possible_radar_entities_packet_wrong_packet_size);
    RUN_TEST(test_provizio_handle_possible_radar_entities_packet_wrong_packet_type);
    RUN_TEST(test_provizio_handle_possible_radar_entities_packet_wrong_protocol_version);
    RUN_TEST(test_provizio_handle_possible_radar_entities_packet_ok);
    RUN_TEST(test_provizio_handle_possible_radars_entities_packet_ok);
    RUN_TEST(test_provizio_handle_entities_packet_frame_indices_overflow);
    RUN_TEST(test_provizio_handle_entities_packet_drop_obsolete_incomplete_frame);
    RUN_TEST(test_provizio_handle_entities_packet_too_many_entities);
    RUN_TEST(test_provizio_return_entities_frame_returns_older_first);
    RUN_TEST(test_provizio_handle_entities_packet_empty_frame);
    RUN_TEST(test_provizio_handle_radars_entities_packet_reuses_existing_context);
    RUN_TEST(test_provizio_handle_radars_entities_packet_out_of_contexts);
    RUN_TEST(test_provizio_test_next_value_handles_nonpositive_range);
    RUN_TEST(test_provizio_handle_entities_packet_frame_index_restart_two_incomplete);
    RUN_TEST(test_provizio_handle_entities_packet_frame_index_restart_one_incomplete);
    RUN_TEST(test_provizio_handle_entities_packet_frame_index_restart_after_few_frames);
    RUN_TEST(test_provizio_handle_entities_packet_late_packets_are_not_restart);
    RUN_TEST(test_provizio_handle_entities_packet_frame_index_restart_threshold);
    RUN_TEST(test_provizio_handle_entities_packet_frame_index_restart_same_frame_index);
    RUN_TEST(test_provizio_handle_entities_packet_frame_index_restart_clock_reset_few_frames);
    RUN_TEST(test_provizio_handle_entities_packet_late_packets_with_placeholder_timestamps_are_not_restart);
    RUN_TEST(test_provizio_handle_entities_packet_late_packet_between_frames_is_not_restart);
    RUN_TEST(test_provizio_handle_entities_packet_frame_index_restart_after_empty_frame);
    RUN_TEST(test_provizio_handle_entities_packet_frame_indices_overflow_two_incomplete);
    RUN_TEST(test_provizio_handle_entities_packet_frame_indices_overflow_other_radar);

    return UNITY_END();
}
