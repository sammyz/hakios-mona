/*
 * libhakios.search.dylib, inserted into searchd (etc/inject.conf).
 *
 * Spotlight's search crashed searchd on every search: Activate -> PRSModelManager loadCannedModels ->
 * loadCannedModelWithType:error: -> -[SSCoreMLInterface initSpecificModel:error:] -> -[NSURL
 * initFileURLWithPath:nil] -> NSInvalidArgumentException, uncaught. The ranking model it wants
 * (spotlight_l2.mlmodelc) is not in iOS: on an iPhone it arrives later as a download into
 * /var/mobile/Library/Spotlight/Resources_V3, which stays empty here, and the "canned" fallback then
 * has no path at all. The model that is looked for first already fails cleanly ("model loading
 * failed with err -1000") and Spotlight goes on without it; this makes the canned one fail the same
 * way -- nil and an NSError -- instead of taking the whole daemon down (and launchd restarting it,
 * and ReportCrash writing a report, five times a search).
 */
#include <objc/message.h>
#include <objc/runtime.h>
#include <stdio.h>

static id (*original_init_specific_model)(id self, SEL selector, id model, id *error);
static unsigned said;

static id
init_specific_model(id self, SEL selector, id model, id *error)
{
	@try {
		return original_init_specific_model(self, selector, model, error);
	} @catch (id exception) {
		if (said++ < 8) {
			id reason = ((id (*)(id, SEL))objc_msgSend)(exception, sel_registerName("reason"));
			const char *text = reason != nil ? ((const char *(*)(id, SEL))objc_msgSend)(reason, sel_registerName("UTF8String")) : NULL;

			fprintf(stderr, "hakios: searchd: -[SSCoreMLInterface initSpecificModel:error:] threw (%s); "
			    "answered as a model that failed to load\n", text != NULL ? text : "?");
		}
		if (error != NULL) {
			id domain = ((id (*)(id, SEL, const char *))objc_msgSend)((id)objc_getClass("NSString"),
			    sel_registerName("stringWithUTF8String:"), "com.hakios.search");

			*error = ((id (*)(id, SEL, id, long, id))objc_msgSend)((id)objc_getClass("NSError"),
			    sel_registerName("errorWithDomain:code:userInfo:"), domain, -1000L, nil);
		}
		return nil;
	}
}

__attribute__((constructor)) static void
search_start(void)
{
	Class interface = objc_getClass("SSCoreMLInterface");
	Method method = interface != Nil ? class_getInstanceMethod(interface, sel_registerName("initSpecificModel:error:")) : NULL;

	if (method == NULL) {
		fprintf(stderr, "hakios: searchd: no -[SSCoreMLInterface initSpecificModel:error:] here; left alone\n");
		return;
	}
	original_init_specific_model = (id (*)(id, SEL, id, id *))method_getImplementation(method);
	method_setImplementation(method, (IMP)init_specific_model);
	fprintf(stderr, "hakios: searchd: a canned ranking model that cannot load is an error, not a crash\n");
}
