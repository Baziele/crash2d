# Crash2D Example Makefile
# Builds the example app using system SFML shared libraries

CXX      := g++
CXXFLAGS := -std=c++17 -Wall -Wextra
INCLUDES := -I../../include
LDFLAGS  := -L../../build/lib
LIBS     := -lcrash2d -lsfml-graphics -lsfml-window -lsfml-system -lGL

PARENT_DIR := ../..
LIBRARY    := $(PARENT_DIR)/build/lib/libcrash2d.a
TARGET     := app

.PHONY: all clean rebuild

all: $(TARGET)

$(TARGET): main.cpp $(LIBRARY)
	$(CXX) $(CXXFLAGS) $(INCLUDES) main.cpp $(LDFLAGS) $(LIBS) -o $@

$(LIBRARY):
	$(MAKE) -C $(PARENT_DIR)

clean:
	rm -f $(TARGET)

rebuild: clean all
