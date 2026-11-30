# Rover firmware core: host library and host test (`make host`, in mk/test.mk). Still the Build section.
CORE_BUILD ?= build
FW_CXX   ?= c++
FW_STD   := -std=c++11 -Wall -Wextra -Werror

ifeq ($(shell uname -s),Darwin)
FW_SOEXT := dylib
else
FW_SOEXT := so
endif

FW_LIB  := $(CORE_BUILD)/librover_core.$(FW_SOEXT)
FW_TEST := $(CORE_BUILD)/test_rover_core
FW_SRCS := firmware/rover/rover_core.cpp
FW_HDRS := firmware/rover/rover_core.h

.PHONY: rover-core-lib firmware-host-build

rover-core-lib: $(FW_LIB) ## the firmware core as a host library, build/librover_core

# Both are renamed into place (mk/build.mk): the twins of several robo-control checkouts load the library.
$(FW_LIB): $(FW_SRCS) $(FW_HDRS)
	@mkdir -p $(CORE_BUILD)
	$(FW_CXX) $(FW_STD) -O2 -fPIC -shared -fvisibility=hidden -o $@.tmp$$$$ $(FW_SRCS) && mv -f $@.tmp$$$$ $@

$(FW_TEST): firmware/host/test_rover_core.cpp $(FW_SRCS) $(FW_HDRS)
	@mkdir -p $(CORE_BUILD)
	$(FW_CXX) $(FW_STD) -O1 -g -fsanitize=address,undefined -fno-sanitize-recover=undefined \
	  -o $@.tmp$$$$ firmware/host/test_rover_core.cpp $(FW_SRCS) && mv -f $@.tmp$$$$ $@

firmware-host-build: $(FW_TEST)

$(CORE_BUILD)/.host.ok: $(FW_TEST)
	$(FW_TEST)
	@touch $@
