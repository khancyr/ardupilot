# Print the source and include lists that one ChibiOS makefile adds.
#
# Used by check_chibios_sources.py, which compares them with
# Tools/ardupilotwaf/chibios_sources.py:
#
#   make -s -f Tools/scripts/check_chibios_sources.mk \
#        CHIBIOS=modules/ChibiOS MK=os/hal/hal.mk print
#
# Only CHIBIOS is set, as in the ArduPilot build: no smart build, no
# configuration directories.

include $(CHIBIOS)/$(MK)

# every ALL* variable the makefile set, so a new kind of list is noticed
ALLVARS := $(sort $(filter ALL%,$(.VARIABLES)))

print:
	@$(foreach v,$(ALLVARS),echo '$(v)=$(strip $($(v)))';)
