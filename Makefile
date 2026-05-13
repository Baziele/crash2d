# Compiler and flags
CC     := g++
AR     := ar
ARFLAGS:= rcs
CFLAGS := -std=c++17 -Wall -Wextra -fPIC -MMD -MP \
          -Idependancies/sfml/include  # vendored SFML headers (Graphics.hpp, etc.)

# Directories
SRC_DIR := src
BUILD_DIR := build
LIB_DIR := $(BUILD_DIR)/lib

# Files
SOURCES := $(shell find $(SRC_DIR) -name '*.cpp')
OBJECTS := $(patsubst $(SRC_DIR)/%.cpp,$(BUILD_DIR)/%.o,$(SOURCES))
DEPS := $(OBJECTS:.o=.d)

# point at your static SFML libraries (adjust paths on your system)
SFML_STATIC := dependancies/sfml/lib/libsfml-graphics-s.a \
               dependancies/sfml/lib/libsfml-window-s.a \
               dependancies/sfml/lib/libsfml-system-s.a

LIBRARY := $(LIB_DIR)/libcrash2d.a

# Targets
.PHONY: all clean examples

all: compile_commands.json $(LIBRARY)

# For clangd / C++ extension (local file, gitignored; absolute paths).
compile_commands.json: scripts/gen_compile_commands.py Makefile
	python3 $(CURDIR)/scripts/gen_compile_commands.py

# Build every examples/<name>/app (uses examples/Makefile.config + vendored SFML).
examples:
	@set -e; for d in examples/*/; do \
	  test -f "$$d/Makefile" || continue; \
	  echo "==> $$d"; \
	  $(MAKE) -C "$$d"; \
	done

$(LIB_DIR):
	mkdir -p $(LIB_DIR)

$(BUILD_DIR)/%.o: $(SRC_DIR)/%.cpp | $(LIB_DIR)
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) -c $< -o $@

$(LIBRARY): $(OBJECTS) | $(LIB_DIR)
	rm -f $@
	$(AR) $(ARFLAGS) $@ $(OBJECTS)

clean:
	rm -rf $(BUILD_DIR)
	rm -f compile_commands.json

-include $(DEPS)