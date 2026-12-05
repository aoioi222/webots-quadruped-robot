C_SOURCES = main.c foot_impedance.c
CFLAGS += -std=c11 -Wall -Wextra
NO_FAT_BINARY = 1
null :=
space := $(null) $(null)
WEBOTS_HOME_PATH ?= $(subst $(space),\ ,$(strip $(subst \,/,$(WEBOTS_HOME))))
include $(WEBOTS_HOME_PATH)/resources/Makefile.include
