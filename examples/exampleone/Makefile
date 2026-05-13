# Crash2D example — include ../Makefile.config from examples/<name>/

include ../Makefile.config

CXX      := g++
CXXFLAGS := -std=c++17 -Wall -Wextra
TARGET   := app

.PHONY: all clean rebuild

all: $(TARGET)

$(TARGET): main.cpp $(LIBRARY)
	$(CXX) $(CXXFLAGS) $(INCLUDES) main.cpp $(LDFLAGS) $(LIBS) -o $@

$(LIBRARY):
	$(MAKE) -C $(REPO_ROOT)

clean:
	rm -f $(TARGET)

rebuild: clean all
