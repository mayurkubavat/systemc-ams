
include $(top_srcdir)/config/Make-rules

SUBDIRS = \
	data_types \
	reporting \
	tracing

INCLUDE_DIR = $(prefix)/include/sc-ams/utility

EXTRA_DIST += \
	CMakeLists.txt
	
install-data-local:
	@$(NORMAL_INSTALL)
	$(mkinstalldirs) $(DESTDIR)$(INCLUDE_DIR)

uninstall-local:
	@$(NORMAL_UNINSTALL)
	-rmdir $(DESTDIR)$(INCLUDE_DIR)

## Taf!
