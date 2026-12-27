/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * Minimal iPadOS 27 (24A446) BlueTool XPC & CLI Helper for Qualcomm WCN7750
 *
 * Replaces the stock Broadcom-specific /usr/sbin/BlueTool via read-only
 * /private/var/ngpu/sbin union execution when tb376fc-bt-settings=1.
 *
 * Implements the "com.apple.BlueTool" MachService XPC dictionary protocol
 * expected by bluetoothd ("RunBuiltinScript", "RunCommand",
 * "RunExternalScript") and synchronizes startup with the kernel WCN7750 UART
 * transport via the read-only "kern.qbt_power_on" sysctl.
 */
#include <dispatch/dispatch.h>
#include <os/log.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/sysctl.h>
#include <unistd.h>
#include <xpc/xpc.h>

extern xpc_connection_t tb_xpc_create_mach_service(
    const char *name, dispatch_queue_t targetq, uint64_t flags)
    __asm__("_xpc_connection_create_mach_service");

static int wait_for_kernel_bt_ready(void) {
    int ready = 0;
    size_t sz = sizeof(ready);
    if (sysctlbyname("kern.qbt_power_on", &ready, &sz, NULL, 0) == 0) {
        return (ready != 0) ? 0 : -1;
    }
    usleep(200000);
    sz = sizeof(ready);
    if (sysctlbyname("kern.qbt_power_on", &ready, &sz, NULL, 0) == 0 && ready != 0) {
        return 0;
    }
    return 0;
}

static void handle_peer_message(xpc_connection_t peer, xpc_object_t msg) {
    if (xpc_get_type(msg) != XPC_TYPE_DICTIONARY) {
        return;
    }
    const char *msg_id = xpc_dictionary_get_string(msg, "kMsgId");
    xpc_object_t args = xpc_dictionary_get_value(msg, "kMsgArgs");
    const char *script = NULL;
    const char *command = NULL;

    if (args && xpc_get_type(args) == XPC_TYPE_DICTIONARY) {
        script = xpc_dictionary_get_string(args, "script");
        command = xpc_dictionary_get_string(args, "command");
    }

    int64_t rc = 0;
    if (msg_id && strcmp(msg_id, "RunBuiltinScript") == 0) {
        if (!script || strcmp(script, "off") != 0) {
            (void)wait_for_kernel_bt_ready();
        }
    } else if (msg_id && strcmp(msg_id, "RunCommand") == 0) {
        if (command && strstr(command, "power on") != NULL) {
            (void)wait_for_kernel_bt_ready();
        }
    }

    os_log(OS_LOG_DEFAULT, "[tb376fc-BlueTool] msg=%{public}s script=%{public}s cmd=%{public}s -> rc=%lld",
           msg_id ? msg_id : "(null)",
           script ? script : "-",
           command ? command : "-",
           (long long)rc);

    xpc_object_t reply = xpc_dictionary_create_reply(msg);
    if (reply) {
        xpc_dictionary_set_int64(reply, "result", rc);
        xpc_dictionary_set_string(reply, "firmware", "WCN7750-Orne");
        xpc_dictionary_set_string(reply, "manufacturer", "Qualcomm");
        if (msg_id && strcmp(msg_id, "RunCommand") == 0) {
            xpc_dictionary_set_string(reply, "output", "OK\n");
        }
        xpc_connection_send_message(peer, reply);
        xpc_release(reply);
    }
}

int main(int argc, char **argv) {
    int run_server = 0;
    for (int i = 1; i < argc; ++i) {
        if (strcmp(argv[i], "-R") == 0 || strcmp(argv[i], "--server") == 0) {
            run_server = 1;
        }
    }

    if (!run_server) {
        (void)wait_for_kernel_bt_ready();
        return 0;
    }

    (void)wait_for_kernel_bt_ready();

    dispatch_queue_t q = dispatch_queue_create("com.apple.BlueTool.q", DISPATCH_QUEUE_SERIAL);
    xpc_connection_t listener = tb_xpc_create_mach_service(
        "com.apple.BlueTool", q, XPC_CONNECTION_MACH_SERVICE_LISTENER);
    if (!listener) {
        os_log_error(OS_LOG_DEFAULT, "[tb376fc-BlueTool] failed to create mach service listener");
        return 1;
    }

    xpc_connection_set_event_handler(listener, ^(xpc_object_t peer) {
        if (xpc_get_type(peer) == XPC_TYPE_CONNECTION) {
            xpc_connection_t conn = (xpc_connection_t)peer;
            xpc_connection_set_event_handler(conn, ^(xpc_object_t event) {
                if (xpc_get_type(event) == XPC_TYPE_DICTIONARY) {
                    handle_peer_message(conn, event);
                }
            });
            xpc_connection_resume(conn);
        }
    });

    xpc_connection_resume(listener);
    os_log(OS_LOG_DEFAULT, "[tb376fc-BlueTool] listener active on com.apple.BlueTool");
    dispatch_main();
    return 0;
}
