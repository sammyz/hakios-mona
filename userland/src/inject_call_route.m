/* The iOS 16.5 call screen expects two CoreAudio routes before it will let a
 * user switch outputs. our call audio program writes to the amplifiers itself.
 * Connect the existing in-call control to that path for local cellular calls.
 * (From Otávio Henrique's call-audio patches to HakiOS for the Redmi K40, xiongnemo/hakios-alioth: MIT, Copyright (c)
 * 2025-2026 the HakiOS authors; changed for mona: the route is kern.hakios.call_audio_route of bsd/dev/hakios.cell.c.
 * Injected into InCallService by userland/stage-cc.sh; it replaces nothing unless the kernel answers.) */
#import <UIKit/UIKit.h>
#include <errno.h>
#include <mach-o/dyld.h>
#include <objc/runtime.h>
#include <stdio.h>
#include <sys/sysctl.h>
#include "hakios_call_route.h"

// PHAudioCallControlsViewController uses 2 for its receiver/speaker toggle.
static const NSUInteger speakerControl = 2;

@protocol CallRouteProvider
- (BOOL)isTelephonyProvider;
@end
@protocol CallRouteCall
- (id<CallRouteProvider>)provider;
- (BOOL)isEndpointOnCurrentDevice;
- (BOOL)isOnHold;
- (BOOL)isRTT;
- (BOOL)isTTY;
@end
@protocol CallRouteContainer
- (id<CallRouteCall>)frontmostCall;
@end
@protocol CallRouteController
- (BOOL)areNonRelayAuxiliaryRoutesAvailable;
@end
@protocol CallRouteCenter
- (id<CallRouteController>)routeController;
@end
@protocol CallRouteButtons
- (void)reloadButtonViewStates;
@end

@interface HKCallControls : UIViewController
- (BOOL)isEnabled;
- (id<CallRouteContainer>)callContainer;
- (id<CallRouteCenter>)callCenter;
- (id<CallRouteButtons>)controlsView;
@end

@interface HKCallRouteWatch : NSObject {
@public
	NSTimer *timer;
	struct hakios_call_route displayed;
	struct hakios_call_route pending;
	NSTimeInterval deadline;
}
@end
@implementation HKCallRouteWatch
@end

static BOOL (*original_enabled)(HKCallControls *, SEL, NSUInteger);
static BOOL (*original_selected)(HKCallControls *, SEL, NSUInteger);
static void (*original_tapped)(HKCallControls *, SEL, NSUInteger, UIView *);
static void (*original_appeared)(HKCallControls *, SEL, BOOL);
static void (*original_disappearing)(HKCallControls *, SEL, BOOL);
static char watch_key;

static BOOL
read_route(struct hakios_call_route *route)
{
	size_t size = sizeof(*route);
	return sysctlbyname(HAKIOS_CALL_ROUTE_SYSCTL, route, &size, NULL, 0) == 0 && size == sizeof(*route);
}

static BOOL
local_route(HKCallControls *controls, struct hakios_call_route *route)
{
	if (![controls isEnabled]) return NO;
	id<CallRouteCall> call = [[controls callContainer] frontmostCall];
	if (![[call provider] isTelephonyProvider] || ![call isEndpointOnCurrentDevice] ||
	    [call isOnHold] || [call isRTT] || [call isTTY]) return NO;
	if ([[[controls callCenter] routeController] areNonRelayAuxiliaryRoutesAvailable]) return NO;
	return read_route(route) && route->generation != 0 && (route->route == 0 || route->route == 1);
}

static void
reconcile_pending(HKCallRouteWatch *watch, struct hakios_call_route route)
{
	if (watch->pending.generation != route.generation || watch->pending.route == route.route ||
	    NSProcessInfo.processInfo.systemUptime >= watch->deadline) watch->pending.generation = 0;
}

static void
refresh_buttons(HKCallControls *controls, HKCallRouteWatch *watch)
{
	struct hakios_call_route route = {0, -1};
	if (!local_route(controls, &route)) route = (struct hakios_call_route){0, -1};
	reconcile_pending(watch, route);
	if (route.generation == watch->displayed.generation && route.route == watch->displayed.route) return;
	if (route.generation && watch->displayed.generation != route.generation)
		fprintf(stderr, "call-audio: speaker button active (session %u)\n", route.generation);
	watch->displayed = route;
	[[controls controlsView] reloadButtonViewStates];
}

static BOOL
button_enabled(HKCallControls *self, SEL cmd, NSUInteger type)
{
	struct hakios_call_route route;
	return (type == speakerControl && local_route(self, &route)) || original_enabled(self, cmd, type);
}

static BOOL
button_selected(HKCallControls *self, SEL cmd, NSUInteger type)
{
	struct hakios_call_route route;
	if (type == speakerControl && local_route(self, &route)) return route.route == 1;
	return original_selected(self, cmd, type);
}

static void
button_tapped(HKCallControls *self, SEL cmd, NSUInteger type, UIView *view)
{
	struct hakios_call_route route;
	if (type != speakerControl || !local_route(self, &route)) {
		original_tapped(self, cmd, type, view);
		return;
	}
	HKCallRouteWatch *watch = objc_getAssociatedObject(self, &watch_key);
	if (watch) reconcile_pending(watch, route);
	/* A second tap may arrive before the worker has applied the first one. */
	int32_t current = watch && watch->pending.generation ? watch->pending.route : route.route;
	route.route = 1 - current;
	if (sysctlbyname(HAKIOS_CALL_ROUTE_SYSCTL, NULL, NULL, &route, sizeof(route)) != 0) {
		if (errno != EAGAIN) perror("call-audio: speaker button");
		return;
	}
	if (watch) {
		watch->pending = route;
		watch->deadline = NSProcessInfo.processInfo.systemUptime + 2;
	}
	fprintf(stderr, "call-audio: speaker button asked for %s (session %u)\n", route.route ? "speaker" : "receiver", route.generation);
}

static void
controls_appeared(HKCallControls *self, SEL cmd, BOOL animated)
{
	original_appeared(self, cmd, animated);
	struct hakios_call_route route;
	if (!read_route(&route) || objc_getAssociatedObject(self, &watch_key)) return;
	HKCallRouteWatch *watch = [HKCallRouteWatch new];
	watch->displayed.route = -1;
	objc_setAssociatedObject(self, &watch_key, watch, OBJC_ASSOCIATION_RETAIN_NONATOMIC);
	__weak HKCallControls *controls = self;
	__weak HKCallRouteWatch *weakWatch = watch;
	watch->timer = [NSTimer timerWithTimeInterval:0.25 repeats:YES block:^(NSTimer *timer) {
		HKCallControls *visible = controls;
		HKCallRouteWatch *watch = weakWatch;
		if (visible && watch) refresh_buttons(visible, watch);
		else [timer invalidate];
	}];
	[NSRunLoop.mainRunLoop addTimer:watch->timer forMode:NSRunLoopCommonModes];
	refresh_buttons(self, watch);
}

static void
controls_disappearing(HKCallControls *self, SEL cmd, BOOL animated)
{
	HKCallRouteWatch *watch = objc_getAssociatedObject(self, &watch_key);
	if (watch) [watch->timer invalidate];
	objc_setAssociatedObject(self, &watch_key, nil, OBJC_ASSOCIATION_RETAIN_NONATOMIC);
	original_disappearing(self, cmd, animated);
}

static void
install_controls(const struct mach_header *header, intptr_t slide)
{
	(void)header;
	(void)slide;
	if (original_enabled) return;
	Class cls = objc_getClass("PHAudioCallControlsViewController");
	if (!cls) return;
	Method enabled = class_getInstanceMethod(cls, @selector(controlTypeIsEnabled:));
	Method selected = class_getInstanceMethod(cls, @selector(controlTypeIsSelected:));
	Method tapped = class_getInstanceMethod(cls, @selector(controlTypeTapped:forView:));
	Method appeared = class_getInstanceMethod(cls, @selector(viewDidAppear:));
	Method disappearing = class_getInstanceMethod(cls, @selector(viewWillDisappear:));
	if (!enabled || !selected || !tapped || !appeared || !disappearing) return;
	original_enabled = (typeof(original_enabled))method_setImplementation(enabled, (IMP)button_enabled);
	original_selected = (typeof(original_selected))method_setImplementation(selected, (IMP)button_selected);
	original_tapped = (typeof(original_tapped))method_setImplementation(tapped, (IMP)button_tapped);
	original_appeared = (typeof(original_appeared))method_setImplementation(appeared, (IMP)controls_appeared);
	original_disappearing = (typeof(original_disappearing))method_setImplementation(disappearing, (IMP)controls_disappearing);
	fprintf(stderr, "call-audio: installed speaker button handler\n");
}

__attribute__((constructor)) static void
call_route_init(void)
{
	struct hakios_call_route route;

	/*
	 * Nothing is replaced unless the kernel answers (ENOENT on a kernel without the route).
	 */
	if (!read_route(&route)) {
		return;
	}
	_dyld_register_func_for_add_image(install_controls);
}
