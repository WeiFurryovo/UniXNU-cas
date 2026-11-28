/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* com.apple.BlueTool for cas (iPadOS 17): bluetoothd's bootstrap XPC service. Derived from
 * https://github.com/UniXNU/QcaBluetooth at a474093 (userland/BlueTool.c, BSD-2-Clause-Patent); the cas changes are
 * the declarations below in place of the SDK's libc/xpc/dispatch headers (built on Linux by scripts/build-bluetool.py, which
 * has no iOS SDK) and no os_log (QbtTransport.c's activity counters in the Wi-Fi log are the evidence).
 * The stock BlueTool only knows Broadcom parts and exits with status 100. Here "boot" and "init" start the controller
 * through kern.qbt_power_on (WifiProbe.c's stage 3 answers it); HCI, pairing, keys and profiles stay in bluetoothd. */
#include <stddef.h>   /* clang's own freestanding headers; Darwin's libc declarations follow */
#include <stdint.h>

extern int *__error(void);
extern int strcmp(const char *, const char *);
#define errno (*__error())
enum { EPERM=1, EIO=5, EINVAL=22, ENOTSUP=45, ENETDOWN=50 };   /* Darwin's <sys/errno.h> */

typedef void *xpc_object_t, *xpc_connection_t, *dispatch_queue_t;
typedef const struct _xpc_type_s *xpc_type_t;
typedef void (^xpc_handler_t)(xpc_object_t);
extern const struct _xpc_type_s _xpc_type_dictionary, _xpc_type_connection;
#define XPC_TYPE_DICTIONARY (&_xpc_type_dictionary)
#define XPC_TYPE_CONNECTION (&_xpc_type_connection)
#define XPC_CONNECTION_MACH_SERVICE_LISTENER 1ULL
extern xpc_type_t xpc_get_type(xpc_object_t);
extern xpc_object_t xpc_dictionary_create_reply(xpc_object_t);
extern const char *xpc_dictionary_get_string(xpc_object_t, const char *);
extern xpc_object_t xpc_dictionary_get_value(xpc_object_t, const char *);
extern void xpc_dictionary_set_int64(xpc_object_t, const char *, int64_t);
extern void xpc_dictionary_set_string(xpc_object_t, const char *, const char *);
extern xpc_connection_t xpc_dictionary_get_remote_connection(xpc_object_t);
extern void xpc_connection_send_message(xpc_connection_t, xpc_object_t);
extern void xpc_release(xpc_object_t);
extern xpc_connection_t xpc_connection_create_mach_service(const char *, dispatch_queue_t, uint64_t);
extern void xpc_connection_set_event_handler(xpc_connection_t, xpc_handler_t);
extern void xpc_connection_set_target_queue(xpc_connection_t, dispatch_queue_t);
extern void xpc_connection_resume(xpc_connection_t);
extern dispatch_queue_t dispatch_queue_create(const char *, const void *);
extern void dispatch_main(void) __attribute__((noreturn));
extern int sysctlbyname(const char *, void *, size_t *, void *, size_t);

static int power_on(void) {
    int result=EIO;size_t length=sizeof(result);
    /* A denied request is not a controller failure: UART.SK connect also starts it. */
    if(sysctlbyname("kern.qbt_power_on",&result,&length,NULL,0))return errno==EPERM?0:errno;
    return length==sizeof(result)?result:EIO;
}
static int state(void) {
    int result=EIO;size_t length=sizeof(result);
    if(sysctlbyname("kern.qbt_boot",&result,&length,NULL,0))return errno;
    return length==sizeof(result)?result:EIO;
}
static void handle(xpc_object_t message) {
    if(xpc_get_type(message)!=XPC_TYPE_DICTIONARY)return;
    xpc_object_t reply=xpc_dictionary_create_reply(message);if(!reply)return;
    const char *id=xpc_dictionary_get_string(message,"kMsgId");
    int error=ENOTSUP;
    if(id && !strcmp(id,"RunBuiltinScript")) {
        xpc_object_t args=xpc_dictionary_get_value(message,"kMsgArgs");
        const char *script=args && xpc_get_type(args)==XPC_TYPE_DICTIONARY?xpc_dictionary_get_string(args,"script"):NULL;
        if(script && (!strcmp(script,"boot") || !strcmp(script,"init")))error=power_on();
        else if(script && !strcmp(script,"deepsleep")){error=state();if(error==ENETDOWN||error==EPERM)error=0;}
        else error=EINVAL;
    }
    xpc_dictionary_set_int64(reply,"result",error?1:0);
    if(!error) {
        char firmware[64]={0};size_t length=sizeof(firmware)-1;
        (void)sysctlbyname("kern.qbt_firmware",firmware,&length,NULL,0);
        xpc_dictionary_set_int64(reply,"manufacturer",29);
        xpc_dictionary_set_string(reply,"firmware",firmware);
    }
    if(id && !strcmp(id,"RunCommand"))xpc_dictionary_set_string(reply,"output","Unsupported controller command");
    xpc_connection_t remote=xpc_dictionary_get_remote_connection(message);
    if(remote)xpc_connection_send_message(remote,reply);
    xpc_release(reply);
}
int main(void) {
    dispatch_queue_t queue=dispatch_queue_create("org.unixnu.bluetooth.bootstrap",NULL);   /* NULL: DISPATCH_QUEUE_SERIAL */
    xpc_connection_t listener=xpc_connection_create_mach_service("com.apple.BlueTool",queue,XPC_CONNECTION_MACH_SERVICE_LISTENER);
    if(!listener)return 1;
    xpc_connection_set_event_handler(listener,^(xpc_object_t peer){
        if(xpc_get_type(peer)!=XPC_TYPE_CONNECTION)return;
        xpc_connection_set_target_queue(peer,queue);
        xpc_connection_set_event_handler(peer,^(xpc_object_t event){handle(event);});
        xpc_connection_resume(peer);
    });
    xpc_connection_resume(listener);dispatch_main();
}
