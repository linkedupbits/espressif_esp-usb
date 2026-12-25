/*
 * SPDX-FileCopyrightText: 2025-2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <stdio.h>
#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>

#include "usb/uvc_host.h"
#include "esp_private/uvc_control.h"
#include "uvc_types_priv.h" // For uvc_host_stream_s internals

#include "mock_add_usb_device.h"
#include "test_fixtures.hpp"

#include "descriptors/logitech_c270.hpp"
#include "descriptors/customer.hpp"
#include "descriptors/customer_dual.hpp"
#include "descriptors/elp_h265.hpp"

extern "C" {
#include "Mockusb_host.h"
}

#define ADD_MOCK_DEV(addr, namespc) REQUIRE(ESP_OK == usb_host_mock_add_device(addr, (const usb_device_desc_t *)namespc::dev_desc, (const usb_config_desc_t *)namespc::cfg_desc))

/**
 * @brief Add mocked devices
 *
 * Mocked devices are defined by a device descriptor, a configuration descriptor and a device address
 */
static void _add_mocked_devices(void)
{
    // Init mocked devices list at the beginning of the test
    usb_host_mock_dev_list_init();

    // Fill mocked devices list
    // @todo add all the cameras
    ADD_MOCK_DEV(1, logitech_c270);
    ADD_MOCK_DEV(2, customer_camera);
    ADD_MOCK_DEV(3, elp_h265);
    ADD_MOCK_DEV(4, customer_camera_dual);
}

SCENARIO("UVC driver install/uninstall", "[installing]")
{
    WHEN("UVC driver is not installed") {
        THEN("Stream cannot be opened") {
            REQUIRE(ESP_ERR_INVALID_STATE == uvc_host_stream_open(nullptr, 1000, nullptr));
        }
        THEN("Uninstallation fails") {
            REQUIRE(ESP_ERR_INVALID_STATE == uvc_host_uninstall());
        }
    }

    WHEN("UVC driver is installed") {
        const uvc_host_driver_config_t uvc_driver_config = {
            .driver_task_stack_size = 4 * 1024,
            .driver_task_priority = 10,
            .xCoreID = tskNO_AFFINITY,
            .create_background_task = true,
            .event_cb = nullptr,
            .user_ctx = nullptr,
        };
        REQUIRE(ESP_OK == test_uvc_host_install(&uvc_driver_config));

        THEN("Installing again fails") {
            REQUIRE(ESP_ERR_INVALID_STATE == uvc_host_install(&uvc_driver_config));
        }

        REQUIRE(ESP_OK == test_uvc_host_uninstall());

        AND_WHEN("UVC driver is installed again") {
            THEN("Installation succeeds") {
                REQUIRE(ESP_OK == test_uvc_host_install(&uvc_driver_config));
                REQUIRE(ESP_OK == test_uvc_host_uninstall());
            }
        }
    }
}

SCENARIO("Test mocked device opening and closing", "[opening]")
{
    // We will put device adding to the SECTION, to run it just once, not repeatedly for all the following SECTIONs
    // (if multiple sections are present)
    SECTION("Add mocked devices") {
        _add_mocked_devices();

        // Optionally, print all the devices
        //usb_host_mock_print_mocked_devices(0xFF);
    }

    SECTION("Install the UVC driver") {
        const uvc_host_driver_config_t uvc_driver_config = {
            .driver_task_stack_size = 4 * 1024,
            .driver_task_priority = 10,
            .xCoreID = tskNO_AFFINITY,
            .create_background_task = true,
            .event_cb = nullptr,
            .user_ctx = nullptr,
        };
        REQUIRE(ESP_OK == test_uvc_host_install(&uvc_driver_config));

        uvc_host_stream_config_t stream_config = {
            .event_cb = nullptr,
            .frame_cb = nullptr,
            .user_ctx = nullptr,
            .usb = {
                .dev_addr = UVC_HOST_ANY_DEV_ADDR,
                .vid = UVC_HOST_ANY_VID,
                .pid = UVC_HOST_ANY_PID,
                .uvc_stream_index = 0,
            },
            .vs_format = {
                .h_res = 1280,
                .v_res = 720,
                .fps = 15,
                .format = UVC_VS_FORMAT_MJPEG,
            },
            .advanced = {
                .number_of_frame_buffers = 3,
                .frame_size = 0,
                .frame_heap_caps = 0,
                .number_of_urbs = 4,
                .urb_size = 10 * 1024,
                .user_frame_buffers = NULL,
            },
        };

        THEN("Stream can be opened") {
            uvc_host_stream_hdl_t stream = nullptr;
            REQUIRE(ESP_OK == test_uvc_host_stream_open(&stream_config, 0, &stream, true));
            REQUIRE(ESP_OK == test_uvc_host_stream_close(stream));
        }

        THEN("Stream close cleans up after interface release failure") {
            uvc_host_stream_hdl_t stream = nullptr;
            REQUIRE(ESP_OK == test_uvc_host_stream_open(&stream_config, 0, &stream, true));
            REQUIRE(ESP_OK == test_uvc_host_stream_close(stream, ESP_ERR_NOT_FOUND));
        }

        THEN("Stream close waits for transfers in flight") {
            uvc_host_stream_hdl_t stream = nullptr;
            REQUIRE(ESP_OK == test_uvc_host_stream_open(&stream_config, 0, &stream, true));
            usb_host_interface_release_ExpectAnyArgsAndReturn(ESP_ERR_INVALID_STATE);
            usb_host_interface_release_ExpectAnyArgsAndReturn(ESP_ERR_INVALID_STATE);
            REQUIRE(ESP_OK == test_uvc_host_stream_close(stream));
        }

        THEN("Stream stays open if transfers in flight do not finish") {
            uvc_host_stream_hdl_t stream = nullptr;
            REQUIRE(ESP_OK == test_uvc_host_stream_open(&stream_config, 0, &stream, true));

            // No transfer may be freed while it is in flight
            usb_host_transfer_free_Stub([](usb_transfer_t *transfer, int call_count) -> esp_err_t {
                FAIL("Transfer in flight was freed");
                return ESP_FAIL;
            });
            for (int i = 0; i < 26; i++) { // First attempt + 25 retries
                usb_host_interface_release_ExpectAnyArgsAndReturn(ESP_ERR_INVALID_STATE);
            }
            REQUIRE(ESP_ERR_INVALID_STATE == uvc_host_stream_close(stream));

            // The transfers have finished, the stream can be closed now
            REQUIRE(ESP_OK == test_uvc_host_stream_close(stream));
        }

        THEN("CTRL transfer that timed out keeps the stream open until it finishes") {
            uvc_host_stream_hdl_t stream = nullptr;
            REQUIRE(ESP_OK == test_uvc_host_stream_open(&stream_config, 0, &stream, true));

            // The device does not respond: the transfer is submitted, but it does not finish
            static usb_transfer_t *ctrl_transfer;
            ctrl_transfer = nullptr;
            usb_host_transfer_submit_control_AddCallback([](usb_host_client_handle_t client_hdl, usb_transfer_t *transfer, int call_count) -> esp_err_t {
                ctrl_transfer = transfer;
                return ESP_OK;
            });
            auto finish_ctrl_transfer = []() {
                ctrl_transfer->status = USB_TRANSFER_STATUS_COMPLETED;
                ctrl_transfer->actual_num_bytes = ctrl_transfer->num_bytes;
                ctrl_transfer->callback(ctrl_transfer);
            };
            uint8_t data = 0;
            auto get_ctrl = [&]() {
                return uvc_host_usb_ctrl(stream, 0xA1, 0x86, 0x0200, 0x0100, sizeof(data), &data);
            };
            usb_host_transfer_submit_control_ExpectAnyArgsAndReturn(ESP_OK);
            REQUIRE(ESP_ERR_TIMEOUT == get_ctrl());
            REQUIRE(ctrl_transfer != nullptr);

            // The transfer is still in flight: it is not submitted again and the device is not closed
            REQUIRE(ESP_ERR_TIMEOUT == get_ctrl());
            REQUIRE(ESP_ERR_INVALID_STATE == uvc_host_stream_close(stream));

            // The late completion does not complete the next request
            finish_ctrl_transfer();
            usb_host_transfer_submit_control_ExpectAnyArgsAndReturn(ESP_OK);
            REQUIRE(ESP_ERR_TIMEOUT == get_ctrl());

            // All transfers have finished, the stream can be closed now
            finish_ctrl_transfer();
            REQUIRE(ESP_OK == test_uvc_host_stream_close(stream));
        }

        THEN("Opening a device that stops responding closes it after its CTRL transfer finishes") {
            // Opening takes 4 requests. The device answers this many of them, and none after that
            static int answered_requests;
            answered_requests = GENERATE(0, 1, 2, 3);
            CAPTURE(answered_requests);

            static usb_transfer_t *ctrl_in_flight;
            static usb_device_handle_t silent_dev;
            static int released, silent_dev_closed, other_dev_closed;
            ctrl_in_flight = nullptr;
            silent_dev = nullptr;
            released = silent_dev_closed = other_dev_closed = 0;

            // USB Host library refuses to open a device that this client has already opened
            usb_host_device_open_Stub([](usb_host_client_handle_t client_hdl, uint8_t dev_addr, usb_device_handle_t *dev_hdl_ret, int call_count) -> esp_err_t {
                if (dev_addr == 1 && silent_dev != nullptr && silent_dev_closed == 0)
                {
                    return ESP_ERR_INVALID_STATE;
                }
                return usb_host_device_open_mock_callback(client_hdl, dev_addr, dev_hdl_ret, call_count);
            });
            usb_host_get_device_descriptor_Stub(usb_host_get_device_descriptor_mock_callback);
            usb_host_get_active_config_descriptor_Stub(usb_host_get_active_config_descriptor_mock_callback);
            usb_host_device_addr_list_fill_Stub(usb_host_device_addr_list_fill_mock_callback);
            usb_host_device_info_Stub(usb_host_device_info_mock_callback);
            usb_host_transfer_submit_control_Stub([](usb_host_client_handle_t client_hdl, usb_transfer_t *transfer, int call_count) -> esp_err_t {
                if (answered_requests > 0)
                {
                    answered_requests--;
                    return usb_host_transfer_submit_control_success_mock_callback(client_hdl, transfer, call_count);
                }
                ctrl_in_flight = transfer;
                silent_dev = transfer->device_handle;
                return ESP_OK;
            });
            usb_host_interface_release_Stub([](usb_host_client_handle_t client_hdl, usb_device_handle_t dev_hdl, uint8_t intf, int call_count) -> esp_err_t {
                released++;
                return ESP_OK;
            });
            // USB Host library aborts, if a device is closed with a CTRL transfer in flight
            usb_host_device_close_Stub([](usb_host_client_handle_t client_hdl, usb_device_handle_t dev_hdl, int call_count) -> esp_err_t {
                if (dev_hdl == silent_dev)
                {
                    CHECK(ctrl_in_flight == nullptr);
                    silent_dev_closed++;
                } else
                {
                    other_dev_closed++;
                }
                return usb_host_device_close_mock_callback(client_hdl, dev_hdl, call_count);
            });

            uvc_host_stream_hdl_t stream = nullptr;
            stream_config.usb.dev_addr = 1;
            usb_host_interface_claim_ExpectAnyArgsAndReturn(ESP_OK);
            REQUIRE(ESP_ERR_TIMEOUT == uvc_host_stream_open(&stream_config, 0, &stream));
            REQUIRE(stream == nullptr);
            REQUIRE(ctrl_in_flight != nullptr);
            CHECK(released == 0);
            REQUIRE(silent_dev_closed == 0);

            // Another device cannot be opened yet, but it has no transfer in flight and is closed at once
            stream_config.usb.dev_addr = 2;
            usb_host_interface_claim_ExpectAnyArgsAndReturn(ESP_OK);
            REQUIRE(ESP_ERR_TIMEOUT == uvc_host_stream_open(&stream_config, 0, &stream));
            REQUIRE(stream == nullptr);
            CHECK(other_dev_closed == 1);
            CHECK(released == 1);

            // The driver still holds the silent device: it cannot be opened again
            stream_config.usb.dev_addr = 1;
            REQUIRE(ESP_ERR_NOT_FOUND == uvc_host_stream_open(&stream_config, 0, &stream));
            REQUIRE(ESP_ERR_INVALID_STATE == uvc_host_uninstall());
            REQUIRE(silent_dev_closed == 0);

            // The transfer finishes, for example because the device was disconnected
            usb_transfer_t *transfer = ctrl_in_flight;
            ctrl_in_flight = nullptr;
            transfer->status = USB_TRANSFER_STATUS_NO_DEVICE;
            transfer->callback(transfer);
            CHECK(silent_dev_closed == 1);
            CHECK(released == 2);

            // The device can be opened again
            usb_host_interface_release_Stub(nullptr);
            REQUIRE(ESP_OK == test_uvc_host_stream_open(&stream_config, 0, &stream, true));
            usb_host_device_close_Stub(nullptr);
            REQUIRE(ESP_OK == test_uvc_host_stream_close(stream));
        }

        THEN("Multiple streams can be opened") {
            uvc_host_stream_hdl_t stream[10];

            // All these cameras support 1280x720@15 MJPEG format
            stream_config.usb.dev_addr = 1; // Same as = 0
            REQUIRE(ESP_OK == test_uvc_host_stream_open(&stream_config, 0, &stream[0], true));
            stream_config.usb.dev_addr = 2;
            REQUIRE(ESP_OK == test_uvc_host_stream_open(&stream_config, 0, &stream[1], false));
            stream_config.usb.dev_addr = 3;
            REQUIRE(ESP_OK == test_uvc_host_stream_open(&stream_config, 0, &stream[2], true));

            REQUIRE(ESP_OK == test_uvc_host_stream_close(stream[0]));
            REQUIRE(ESP_OK == test_uvc_host_stream_close(stream[1]));
            REQUIRE(ESP_OK == test_uvc_host_stream_close(stream[2]));
        }

        THEN("Multiple streams from the same device can be opened") {
            uvc_host_stream_hdl_t stream[2];

            stream_config.usb.dev_addr = 4; // Dual camera
            stream_config.vs_format.h_res = 720;
            stream_config.vs_format.v_res = 1280;
            REQUIRE(ESP_OK == test_uvc_host_stream_open(&stream_config, 0, &stream[0], true));

            stream_config.vs_format.h_res = 640;
            stream_config.vs_format.v_res = 480;
            stream_config.vs_format.format = UVC_VS_FORMAT_H265;
            stream_config.usb.uvc_stream_index = 1;
            REQUIRE(ESP_OK == test_uvc_host_stream_open(&stream_config, 0, &stream[1], true));

            REQUIRE(ESP_OK == test_uvc_host_stream_close(stream[0]));
            REQUIRE(ESP_OK == test_uvc_host_stream_close(stream[1]));
        }

        THEN("Non-existent VID/PID cannot be opened") {
            uvc_host_stream_hdl_t stream = nullptr;
            stream_config.usb.vid = 1;
            stream_config.usb.pid = 1;
            REQUIRE(ESP_ERR_NOT_FOUND == uvc_host_stream_open(&stream_config, 0, &stream));
            REQUIRE(stream == nullptr);
        }

        THEN("Non-existent address cannot be opened") {
            uvc_host_stream_hdl_t stream = nullptr;
            stream_config.usb.dev_addr = 30;
            REQUIRE(ESP_ERR_NOT_FOUND == uvc_host_stream_open(&stream_config, 0, &stream));
            REQUIRE(stream == nullptr);
        }

        THEN("One stream cannot be opened twice") {
            uvc_host_stream_hdl_t stream = nullptr;
            uvc_host_stream_hdl_t stream2 = nullptr;
            stream_config.usb.vid = 0x046D;
            stream_config.usb.pid = 0x0825;
            REQUIRE(ESP_OK == test_uvc_host_stream_open(&stream_config, 0, &stream, true));

            // Second call to claim the same interface will fail in usb_host_lib
            usb_host_interface_claim_ExpectAnyArgsAndReturn(ESP_FAIL);
            REQUIRE_FALSE(ESP_OK == uvc_host_stream_open(&stream_config, 0, &stream2));

            REQUIRE(ESP_OK == test_uvc_host_stream_close(stream));
        }

        REQUIRE(ESP_OK == test_uvc_host_uninstall());
    }
}

SCENARIO("Test mocked device format negotiation", "[opening]")
{
    // We will put device adding to the SECTION, to run it just once, not repeatedly for all the following SECTIONs
    // (if multiple sections are present)
    SECTION("Add mocked devices") {
        _add_mocked_devices();

        // Optionally, print all the devices
        //usb_host_mock_print_mocked_devices(0xFF);
    }

    SECTION("Install the UVC driver") {
        const uvc_host_driver_config_t uvc_driver_config = {
            .driver_task_stack_size = 4 * 1024,
            .driver_task_priority = 10,
            .xCoreID = tskNO_AFFINITY,
            .create_background_task = true,
            .event_cb = nullptr,
            .user_ctx = nullptr,
        };
        REQUIRE(ESP_OK == test_uvc_host_install(&uvc_driver_config));

        uvc_host_stream_config_t stream_config = {
            .event_cb = nullptr,
            .frame_cb = nullptr,
            .user_ctx = nullptr,
            .usb = {
                .dev_addr = UVC_HOST_ANY_DEV_ADDR,
                .vid = UVC_HOST_ANY_VID,
                .pid = UVC_HOST_ANY_PID,
                .uvc_stream_index = 0,
            },
            .vs_format = {
                .h_res = 1280,
                .v_res = 720,
                .fps = 15,
                .format = UVC_VS_FORMAT_MJPEG,
            },
            .advanced = {
                .number_of_frame_buffers = 3,
                .frame_size = 0,
                .frame_heap_caps = 0,
                .number_of_urbs = 4,
                .urb_size = 10 * 1024,
                .user_frame_buffers = NULL,
            },
        };

        THEN("Stream can be opened with default FPS value") {
            uvc_host_stream_hdl_t stream = nullptr;
            stream_config.vs_format.fps = 0;
            REQUIRE(ESP_OK == test_uvc_host_stream_open(&stream_config, 0, &stream, true));
            REQUIRE(ESP_OK == test_uvc_host_stream_close(stream));
        }

        // @todo this test is not working, because the mock does not support default format negotiation
        // To make it work, we must implement our own usb_host_transfer_submit_control_success_mock_callback()
        // that would return the default format
        // THEN("Stream can be opened with default format") {
        //     uvc_host_stream_hdl_t stream = nullptr;
        //     stream_config.vs_format.format = UVC_VS_FORMAT_DEFAULT;
        //     REQUIRE(ESP_OK == test_uvc_host_stream_open(&stream_config, 0, &stream, true));
        //     REQUIRE(ESP_OK == test_uvc_host_stream_close(stream));
        // }

        REQUIRE(ESP_OK == test_uvc_host_uninstall());
    }
}

#define NUMBER_OF_URBS 4
SCENARIO("Test mocked device URB allocation", "[opening]")
{
    // We will put device adding to the SECTION, to run it just once, not repeatedly for all the following SECTIONs
    // (if multiple sections are present)
    SECTION("Add mocked devices") {
        _add_mocked_devices();

        // Optionally, print all the devices
        //usb_host_mock_print_mocked_devices(0xFF);
    }

    SECTION("Install the UVC driver") {
        const uvc_host_driver_config_t uvc_driver_config = {
            .driver_task_stack_size = 4 * 1024,
            .driver_task_priority = 10,
            .xCoreID = tskNO_AFFINITY,
            .create_background_task = true,
            .event_cb = nullptr,
            .user_ctx = nullptr,
        };
        REQUIRE(ESP_OK == test_uvc_host_install(&uvc_driver_config));

        uvc_host_stream_config_t stream_config = {
            .event_cb = nullptr,
            .frame_cb = nullptr,
            .user_ctx = nullptr,
            .usb = {
                .dev_addr = UVC_HOST_ANY_DEV_ADDR,
                .vid = UVC_HOST_ANY_VID,
                .pid = UVC_HOST_ANY_PID,
                .uvc_stream_index = 0,
            },
            .vs_format = {
                .h_res = 1280,
                .v_res = 720,
                .fps = 15,
                .format = UVC_VS_FORMAT_MJPEG,
            },
            .advanced = {
                .number_of_frame_buffers = 3,
                .frame_size = 0,
                .frame_heap_caps = 0,
                .number_of_urbs = NUMBER_OF_URBS,
                .urb_size = 0,
                .user_frame_buffers = NULL,
            },
        };

        THEN("URB size default") {
            uvc_host_stream_hdl_t stream = nullptr;
            REQUIRE(ESP_OK == test_uvc_host_stream_open(&stream_config, 0, &stream, true));
            REQUIRE(stream->constant.num_of_xfers == NUMBER_OF_URBS);
            // This camera offers 1020 MPS with 2 extra transaction in a microframe, so 3 * 1020 = 3060
            // Default URB size is 4 * MPS, so 4 * 3060 = 12240
            REQUIRE(stream->constant.xfers[0]->data_buffer_size == 4 * 3060);
            REQUIRE(ESP_OK == test_uvc_host_stream_close(stream));
        }

        THEN("URB size greater than MPS") {
            uvc_host_stream_hdl_t stream = nullptr;
            stream_config.advanced.urb_size = 2 * 3060; // 2 * MPS
            REQUIRE(ESP_OK == test_uvc_host_stream_open(&stream_config, 0, &stream, true));
            REQUIRE(stream->constant.num_of_xfers == NUMBER_OF_URBS);
            REQUIRE(stream->constant.xfers[0]->data_buffer_size == 2 * 3060);
            REQUIRE(ESP_OK == test_uvc_host_stream_close(stream));
        }

        THEN("URB size greater than default") {
            uvc_host_stream_hdl_t stream = nullptr;
            stream_config.advanced.urb_size = 6 * 3060; // 6 * MPS
            REQUIRE(ESP_OK == test_uvc_host_stream_open(&stream_config, 0, &stream, true));
            REQUIRE(stream->constant.num_of_xfers == NUMBER_OF_URBS);
            REQUIRE(stream->constant.xfers[0]->data_buffer_size == 6 * 3060);
            REQUIRE(ESP_OK == test_uvc_host_stream_close(stream));
        }

        THEN("URB size cannot be smaller than MPS") {
            uvc_host_stream_hdl_t stream = nullptr;
            stream_config.advanced.urb_size = 500;
            REQUIRE(ESP_OK == test_uvc_host_stream_open(&stream_config, 0, &stream, true));
            REQUIRE(stream->constant.num_of_xfers == NUMBER_OF_URBS);
            // This camera offers 1020 MPS with 2 extra transaction in a microframe, so 3 * 1020 = 3060
            // This is the minimum URB size, even if user requested smaller
            REQUIRE(stream->constant.xfers[0]->data_buffer_size == 3060);
            REQUIRE(ESP_OK == test_uvc_host_stream_close(stream));
        }

        THEN("URB size must be integer multiple of MPS") {
            uvc_host_stream_hdl_t stream = nullptr;
            stream_config.advanced.urb_size = 3500;
            REQUIRE(ESP_OK == test_uvc_host_stream_open(&stream_config, 0, &stream, true));
            REQUIRE(stream->constant.num_of_xfers == NUMBER_OF_URBS);
            // This camera offers 1020 MPS with 2 extra transaction in a microframe, so 3 * 1020 = 3060
            // The driver should round up the requested URB size to the nearest multiple of MPS, which is 6120
            REQUIRE(stream->constant.xfers[0]->data_buffer_size == 2 * 3060);
            REQUIRE(ESP_OK == test_uvc_host_stream_close(stream));
        }

        REQUIRE(ESP_OK == test_uvc_host_uninstall());
    }
}
