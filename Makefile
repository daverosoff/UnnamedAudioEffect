# Project Name
TARGET = DaveEffect

# Sources
CPP_SOURCES = $(TARGET).cpp 
CPP_SOURCES += max7219.cpp

# Library Locations
LIBDAISY_DIR = /home/dave/daisy/libDaisy
DAISYSP_DIR = /home/dave/daisy/DaisySP

# Use LGPL headers
USE_DAISYSP_LGPL = 1

# format floats
LDFLAGS = -u _printf_float

# Core location, and generic Makefile.
SYSTEM_FILES_DIR = $(LIBDAISY_DIR)/core
include $(SYSTEM_FILES_DIR)/Makefile
