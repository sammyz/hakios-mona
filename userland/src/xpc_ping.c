/*
 * xpc_ping SERVICE [KEY=VALUE...]: connect to a launchd Mach service over XPC, send one dictionary
 * (empty, or the given string keys) and say what comes back -- a reply, or the error the connection
 * gets (interrupted: the daemon started and died; invalid: launchd knows no such service). The way to
 * see whether launchd starts an on-demand daemon at all, without the application that would ask.
 */
#include <dispatch/dispatch.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>

/* The iOS SDK has no xpc/xpc.h: the little of libxpc (in libSystem) used here. */
typedef void *xpc_object_t;
typedef xpc_object_t xpc_connection_t;
typedef const struct _xpc_type_s *xpc_type_t;
extern const struct _xpc_type_s _xpc_type_error;
#define XPC_TYPE_ERROR (&_xpc_type_error)
extern xpc_connection_t xpc_connection_create_mach_service(const char *name, dispatch_queue_t queue, uint64_t flags);
extern void xpc_connection_set_event_handler(xpc_connection_t connection, void (^handler)(xpc_object_t));
extern void xpc_connection_resume(xpc_connection_t connection);
extern xpc_object_t xpc_connection_send_message_with_reply_sync(xpc_connection_t connection, xpc_object_t message);
extern pid_t xpc_connection_get_pid(xpc_connection_t connection);
extern xpc_object_t xpc_dictionary_create(const char *const *keys, const xpc_object_t *values, size_t count);
extern void xpc_dictionary_set_string(xpc_object_t dictionary, const char *key, const char *string);
extern char *xpc_copy_description(xpc_object_t object);
extern xpc_type_t xpc_get_type(xpc_object_t object);

int
main(int argc, char **argv)
{
	if (argc < 2) {
		fprintf(stderr, "usage: xpc_ping SERVICE [KEY=VALUE...]\n");
		return 2;
	}
	xpc_connection_t c = xpc_connection_create_mach_service(argv[1], NULL, 0);
	xpc_connection_set_event_handler(c, ^(xpc_object_t event) {
		char *d = xpc_copy_description(event);
		printf("xpc_ping: event: %s\n", d);
		free(d);
	});
	xpc_connection_resume(c);

	xpc_object_t message = xpc_dictionary_create(NULL, NULL, 0);
	for (int i = 2; i < argc; i++) {
		char *eq = strchr(argv[i], '=');
		if (eq != NULL) {
			*eq = 0;
			xpc_dictionary_set_string(message, argv[i], eq + 1);
		}
	}
	xpc_object_t reply = xpc_connection_send_message_with_reply_sync(c, message);
	char *d = xpc_copy_description(reply);
	printf("xpc_ping: %s: reply: %s\n", argv[1], d);
	free(d);
	printf("xpc_ping: the daemon's pid: %d\n", xpc_connection_get_pid(c));
	return xpc_get_type(reply) == XPC_TYPE_ERROR;
}
