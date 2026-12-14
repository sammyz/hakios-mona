/*
 * imp_find LIBRARY OFFSET... -- which Objective-C method holds an offset in a library of the shared cache.
 *
 * A crash report names frames as LIBRARY + offset with the symbol "<redacted>": the cache's local symbols are
 * not on the phone. The Objective-C runtime still knows every method's implementation address, so this
 * loads LIBRARY (a full path), finds its base, and for each OFFSET prints the method whose implementation is
 * the closest one at or below it -- with the distance, so a far match (a C or Swift function after the
 * method) can be told apart -- and dladdr's nearest exported symbol as a second opinion.
 */
#include <dlfcn.h>
#include <mach-o/dyld.h>
#include <objc/runtime.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

int
main(int argc, char **argv)
{
	uintptr_t base = 0;
	unsigned classes = 0;
	const char **names;

	if (argc < 3) {
		fprintf(stderr, "usage: imp_find LIBRARY-PATH OFFSET...\n");
		return 2;
	}
	if (dlopen(argv[1], RTLD_NOW) == NULL) {
		fprintf(stderr, "dlopen %s: %s\n", argv[1], dlerror());
		return 1;
	}
	for (uint32_t i = 0; i < _dyld_image_count(); i++) {
		if (strcmp(_dyld_get_image_name(i), argv[1]) == 0) {
			base = (uintptr_t)_dyld_get_image_header(i);
		}
	}
	if (base == 0) {
		fprintf(stderr, "%s: loaded but not found among the images\n", argv[1]);
		return 1;
	}
	names = objc_copyClassNamesForImage(argv[1], &classes);
	printf("%s: base %#lx, %u classes\n", argv[1], (unsigned long)base, classes);
	for (int a = 2; a < argc; a++) {
		uintptr_t target = base + strtoull(argv[a], NULL, 16), best = 0;
		char where[512] = "(no method below it)";
		Dl_info info;

		for (unsigned c = 0; c < classes; c++) {
			Class cls = objc_getClass(names[c]);

			for (int meta = 0; meta < 2 && cls; meta++) {
				Class k = meta ? object_getClass((id)cls) : cls;
				unsigned count = 0;
				Method *methods = class_copyMethodList(k, &count);

				for (unsigned m = 0; m < count; m++) {
					uintptr_t imp = (uintptr_t)method_getImplementation(methods[m]);

					if (imp <= target && imp > best) {
						best = imp;
						snprintf(where, sizeof(where), "%c[%s %s]", meta ? '+' : '-', names[c],
						    sel_getName(method_getName(methods[m])));
					}
				}
				free(methods);
			}
		}
		printf("  %s: %s +%#lx", argv[a], where, best ? (unsigned long)(target - best) : 0ul);
		if (dladdr((void *)target, &info) && info.dli_sname) {
			printf("   (dladdr: %s +%#lx)", info.dli_sname, (unsigned long)(target - (uintptr_t)info.dli_saddr));
		}
		printf("\n");
	}
	return 0;
}
