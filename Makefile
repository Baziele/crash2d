# Compiler and flags
CC     := g++
AR     := ar
ARFLAGS:= rcs
CFLAGS := -Wall -Wextra -fPIC             # PIC is still recommended

# Directories
SRC_DIR := src
BUILD_DIR := build
LIB_DIR := $(BUILD_DIR)/lib

# Files
SOURCES := $(shell find $(SRC_DIR) -name '*.cpp')
OBJECTS := $(patsubst $(SRC_DIR)/%.cpp,$(BUILD_DIR)/%.o,$(SOURCES))

# point at your static SFML libraries (adjust paths on your system)
SFML_STATIC := dependancies/sfml/lib/libsfml-graphics-s.a \
               dependancies/sfml/lib/libsfml-window-s.a \
               dependancies/sfml/lib/libsfml-system-s.a

LIBRARY := $(LIB_DIR)/libcrash2d.a

# Targets
.PHONY: all clean

all: $(LIBRARY)

$(LIB_DIR):
	mkdir -p $(LIB_DIR)

$(BUILD_DIR)/%.o: $(SRC_DIR)/%.cpp | $(LIB_DIR)
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) -c $< -o $@

$(LIBRARY): $(OBJECTS) | $(LIB_DIR)
	$(AR) $(ARFLAGS) $@ $(OBJECTS) $(SFML_STATIC)

clean:
	rm -rf $(BUILD_DIR)