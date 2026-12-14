/*
 * The C++ half of libhakios.app (src/inject_app.c): when an application dies of an uncaught C++
 * exception -- not an NSException, so no Objective-C hook sees it -- libc++abi's terminate handler
 * calls abort() while the exception is still the one being handled. The SIGABRT handler asks this
 * for its type and what() text, to say them as the exit reason.
 */
#include <cxxabi.h>
#include <exception>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <typeinfo>

extern "C" int
hakios_cxx_exception(char *buffer, size_t size)
{
	std::type_info *type = abi::__cxa_current_exception_type();
	int status = 0, n = 0;

	if (type == nullptr || size == 0) {
		return 0;
	}
	char *name = abi::__cxa_demangle(type->name(), nullptr, nullptr, &status);
	try {
		throw;
	} catch (const std::exception &e) {
		n = snprintf(buffer, size, "uncaught C++ exception %s: %s", name != nullptr ? name : type->name(), e.what());
	} catch (...) {
		n = snprintf(buffer, size, "uncaught C++ exception %s", name != nullptr ? name : type->name());
	}
	free(name);
	return n;
}

/* The thrown object of the exception being handled: for an Objective-C exception, a block whose first word is the id. */
extern "C" void *
hakios_cxx_object(void)
{
	std::exception_ptr current = std::current_exception();  /* (libc++: one word, the thrown object) */
	void *object = nullptr;

	static_assert(sizeof(current) == sizeof(object), "exception_ptr is not one pointer");
	memcpy(&object, &current, sizeof(object));
	return object;      /* (still alive after this: the terminate handler holds the exception) */
}
