################################################################################
######################### User configurable parameters #########################
# filename extensions
CEXTS:=c
ASMEXTS:=s S
CXXEXTS:=cpp c++ cc

# probably shouldn't modify these, but you may need them below
ROOT=.
FWDIR:=$(ROOT)/firmware
BINDIR=$(ROOT)/bin
SRCDIR=$(ROOT)/src
INCDIR=$(ROOT)/include

WARNFLAGS+=
EXTRA_CFLAGS=
EXTRA_CXXFLAGS=

# Set to 1 to enable hot/cold linking
USE_PACKAGE:=1

# Add libraries you do not wish to include in the cold image here
# EXCLUDE_COLD_LIBRARIES:= $(FWDIR)/your_library.a
EXCLUDE_COLD_LIBRARIES:= 

# Set this to 1 to add additional rules to compile your project as a PROS library template
IS_LIBRARY:=1
LIBNAME:=Echo
VERSION:=0.2.0-beta.1

# EXCLUDE_SRC_FROM_LIB= $(SRCDIR)/unpublishedfile.c
# this line excludes opcontrol.c and similar files
# every .cpp directly in src/ is robot code, not library code
EXCLUDE_SRC_FROM_LIB+=$(wildcard $(SRCDIR)/*.cpp)

# build an example instead of the blank starter in src/: make EXAMPLE=competition-robot
EXAMPLE?=
ifneq ($(EXAMPLE),)
EXAMPLE_DIR:=$(ROOT)/examples/$(EXAMPLE)
EXAMPLE_SRC:=$(wildcard $(EXAMPLE_DIR)/src/*.cpp)
ifeq ($(EXAMPLE_SRC),)
$(error There is no example called "$(EXAMPLE)". Look in the examples folder)
endif
EXCLUDE_SRCDIRS+=$(wildcard $(SRCDIR)/*.cpp)
ELF_DEPS+=$(patsubst $(EXAMPLE_DIR)/src/%,$(BINDIR)/examples/$(EXAMPLE)/%.o,$(EXAMPLE_SRC))
endif
# relink when switching between them, so the last one built is never uploaded by mistake
ifneq ($(shell cat $(BINDIR)/.example 2>/dev/null),app:$(EXAMPLE))
$(shell mkdir -p $(BINDIR) && rm -f $(BINDIR)/hot.package.* $(BINDIR)/monolith.* && echo "app:$(EXAMPLE)" > $(BINDIR)/.example)
endif

# files that get distributed to every user (beyond your source archive) - add
# whatever files you want here. This line is configured to add all header files
# that are in the the include directory get exported

TEMPLATE_FILES=$(INCDIR)/echo/*.hpp $(INCDIR)/echo/logger/*.hpp $(INCDIR)/echo/chassis/*.hpp $(INCDIR)/fmt/*.h $(INCDIR)/fmt/LICENSE $(FWDIR)/hot-cold-asset.mk $(ROOT)/static/example.txt $(INCDIR)/echo/LICENSE $(INCDIR)/echo/README.md $(INCDIR)/echo/VERSION

.DEFAULT_GOAL=quick

################################################################################
################################################################################
########## Nothing below this line should be edited by typical users ###########
# the license and version travel with the headers, and nothing in TEMPLATE_FILES may be missing.
# PROS would leave a missing file out without saying so
$(INCDIR)/echo/LICENSE: $(ROOT)/LICENSE
	cp $< $@
$(INCDIR)/echo/VERSION: $(ROOT)/Makefile
	echo $(VERSION) > $@

.PHONY: check-template-files
check-template-files: $(INCDIR)/echo/LICENSE $(INCDIR)/echo/VERSION
	@for f in $(TEMPLATE_FILES); do test -e "$$f" || { echo "missing template file: $$f"; exit 1; }; done

template:: check-template-files

-include ./common.mk

ifneq ($(EXAMPLE),)
$(BINDIR)/examples/$(EXAMPLE)/%.cpp.o: $(EXAMPLE_DIR)/src/%.cpp $(wildcard $(EXAMPLE_DIR)/include/*) $(wildcard $(INCDIR)/echo/*.hpp $(INCDIR)/echo/*/*.hpp)
	@mkdir -p $(dir $@)
	$(call test_output_2,Compiled $< ,$(CXX) -c -iquote"$(EXAMPLE_DIR)/include" $(INCLUDE) $(CXXFLAGS) $(EXTRA_CXXFLAGS) -o $@ $<,$(OK_STRING))
endif
