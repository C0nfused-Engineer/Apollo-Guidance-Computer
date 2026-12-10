# Makefile for Apollo Guidance Computer  (Linux and Windows/MinGW)
#
# Common commands (run from the repo root). On Windows, use MSYS2 make
# (`pacman -S make`) or mingw32-make; both work from Notepad++/NppExec.
#   make                 build everything in debug mode
#   make test            build and run the test executable
#   make run             build and run the scenario runner
#   make BUILD=release   optimized build (-O3), output in build/release/
#   make app             build the raylib app (Phase 7, needs raylib)
#   make clean           delete build/
#   make help            show this list
#
# Options (add to any command):
#   BUILD=debug|release  default debug
#   SAN=0|1              sanitizers in debug (default 1 on Linux, 0 on Windows;
#                        MinGW doesn't support them)
#   STATIC=0|1           link with -static (default 1 on Windows, 0 on Linux)
#   CXX=clang++          use a different compiler
#   ARGS="..."           extra arguments passed to `make run`
#   RAYLIB_PATH=C:/raylib/raylib/src   Windows only: where raylib.h and
#                        libraylib.a live, if not on the compiler's search path
#
# Layout it expects:
#   src/<module>/*.h, *.cpp   simulation core -> build/<mode>/libsimcore.a
#   apps/scenario_runner/*.cpp headless runner -> build/<mode>/scenario_runner
#   apps/agc/*.cpp            raylib app      -> build/<mode>/agc
#   tests/*.cpp               tests           -> build/<mode>/tests
# New .cpp files are picked up automatically; no edits needed here.

# ---------------------------------------------------------------- platform
# Windows with a Unix sh available (MSYS2 usr\bin on PATH, or running inside
# an MSYS2 shell): Unix commands, .exe outputs, static linking.
# Windows with no sh at all: plain cmd.exe commands.
ifeq ($(OS),Windows_NT)
  WINDOWS := 1
  EXE     := .exe
  SAN     ?= 0
  STATIC  ?= 1
  ifneq ($(findstring sh,$(notdir $(SHELL))),)
    POSIX_SHELL := 1
  endif
else
  WINDOWS :=
  EXE     :=
  SAN     ?= 1
  STATIC  ?= 0
  POSIX_SHELL := 1
endif

ifeq ($(POSIX_SHELL),1)
  native   = $(1)
  MKDIR    = mkdir -p "$(1)"
  RMDIR    = rm -rf "$(1)"
else
  SHELL   := cmd.exe
  native   = $(subst /,\,$(1))
  MKDIR    = if not exist "$(call native,$(1))" mkdir "$(call native,$(1))"
  RMDIR    = if exist "$(call native,$(1))" rmdir /s /q "$(call native,$(1))"
endif

# ---------------------------------------------------------------- settings
BUILD    ?= debug
CXXSTD   := -std=c++20

BUILD_DIR := build/$(BUILD)

WARNINGS := -Wall -Wextra -Wpedantic -Wshadow -Wconversion -Wno-sign-conversion
INCLUDES := -Isrc
DEPFLAGS  = -MMD -MP

# Never add -ffast-math: it breaks bit-for-bit determinism.
# -ffp-contract=off stops the compiler fusing a*b+c into FMA instructions
# (GCC does this by default with -march=native), which rounds differently.
FPFLAGS := -ffp-contract=off

ifeq ($(BUILD),release)
  OPT := -O3 -DNDEBUG
else ifeq ($(BUILD),debug)
  OPT := -O0 -g3
  ifeq ($(SAN),1)
    OPT     += -fsanitize=address,undefined -fno-omit-frame-pointer
    LDFLAGS += -fsanitize=address,undefined
  endif
else
  $(error BUILD must be debug or release, got '$(BUILD)')
endif

# Static linking: the .exe runs without MSYS2's DLLs on PATH.
# (Sanitizers can't be linked statically, so they win if both are on.)
ifeq ($(STATIC),1)
  ifneq ($(SAN),1)
    LDFLAGS += -static
  endif
endif

CXXFLAGS := $(CXXSTD) $(WARNINGS) $(OPT) $(FPFLAGS) $(INCLUDES) $(EXTRA_CXXFLAGS)
LDLIBS   := -lm

# ---------------------------------------------------------------- sources
# Recursive search written in make itself, so it needs no `find` command.
rwildcard = $(foreach d,$(wildcard $(1:=/*)),$(call rwildcard,$(d),$(2)) $(filter $(subst *,%,$(2)),$(d)))

CORE_SRCS   := $(strip $(call rwildcard,src,*.cpp))
RUNNER_SRCS := $(strip $(call rwildcard,apps/scenario_runner,*.cpp))
APP_SRCS    := $(strip $(call rwildcard,apps/agc,*.cpp))
TEST_SRCS   := $(strip $(call rwildcard,tests,*.cpp))

obj = $(patsubst %.cpp,$(BUILD_DIR)/obj/%.o,$(1))

CORE_OBJS   := $(call obj,$(CORE_SRCS))
RUNNER_OBJS := $(call obj,$(RUNNER_SRCS))
APP_OBJS    := $(call obj,$(APP_SRCS))
TEST_OBJS   := $(call obj,$(TEST_SRCS))

# The core library exists only once src/ has at least one .cpp.
# While everything is header-only, executables just use the headers.
ifneq ($(CORE_SRCS),)
  CORE_LIB := $(BUILD_DIR)/libsimcore.a
endif

RUNNER := $(BUILD_DIR)/scenario_runner$(EXE)
APP    := $(BUILD_DIR)/agc$(EXE)
TESTS  := $(BUILD_DIR)/tests$(EXE)

# raylib, used only when building the app
ifneq ($(RAYLIB_PATH),)
  RAYLIB_CFLAGS := -I$(RAYLIB_PATH)
  RAYLIB_LIBS   := -L$(RAYLIB_PATH) -lraylib -lopengl32 -lgdi32 -lwinmm
else ifeq ($(POSIX_SHELL)$(WINDOWS),11)
  # MSYS2: `pacman -S mingw-w64-ucrt-x86_64-raylib` provides a pkg-config file
  RAYLIB_CFLAGS = $(shell pkg-config --cflags raylib 2>/dev/null)
  RAYLIB_LIBS   = $(shell pkg-config --static --libs raylib 2>/dev/null || echo -lraylib -lopengl32 -lgdi32 -lwinmm)
else ifeq ($(WINDOWS),1)
  RAYLIB_CFLAGS :=
  RAYLIB_LIBS   := -lraylib -lopengl32 -lgdi32 -lwinmm
else
  RAYLIB_CFLAGS = $(shell pkg-config --cflags raylib 2>/dev/null)
  RAYLIB_LIBS   = $(shell pkg-config --libs raylib 2>/dev/null || echo -lraylib)
endif

# ---------------------------------------------------------------- targets
.PHONY: all runner tests test run app clean help no-runner no-tests no-app
.DEFAULT_GOAL := all

all: runner tests

runner: $(if $(RUNNER_SRCS),$(RUNNER),no-runner)
tests:  $(if $(TEST_SRCS),$(TESTS),no-tests)

test: tests
ifneq ($(TEST_SRCS),)
	@echo == running tests: $(BUILD) ==
	$(call native,./$(TESTS))
endif

run: runner
ifneq ($(RUNNER_SRCS),)
	$(call native,./$(RUNNER)) $(ARGS)
endif

app: $(if $(APP_SRCS),$(APP),no-app)

no-runner:
	@echo note: apps/scenario_runner/ has no .cpp files yet, skipping runner
no-tests:
	@echo note: tests/ has no .cpp files yet, skipping tests
no-app:
	@echo note: apps/agc/ has no .cpp files yet, skipping app

$(CORE_LIB): $(CORE_OBJS)
	@$(call MKDIR,$(patsubst %/,%,$(dir $@)))
	$(AR) rcs $@ $^

$(RUNNER): $(RUNNER_OBJS) $(CORE_LIB)
	@$(call MKDIR,$(patsubst %/,%,$(dir $@)))
	$(CXX) $(LDFLAGS) $^ $(LDLIBS) -o $@

$(TESTS): $(TEST_OBJS) $(CORE_LIB)
	@$(call MKDIR,$(patsubst %/,%,$(dir $@)))
	$(CXX) $(LDFLAGS) $^ $(LDLIBS) -o $@

$(APP): $(APP_OBJS) $(CORE_LIB)
	@$(call MKDIR,$(patsubst %/,%,$(dir $@)))
	$(CXX) $(LDFLAGS) $^ $(RAYLIB_LIBS) $(LDLIBS) -o $@

# App sources get raylib's include flags; everything else does not.
$(BUILD_DIR)/obj/apps/agc/%.o: apps/agc/%.cpp
	@$(call MKDIR,$(patsubst %/,%,$(dir $@)))
	$(CXX) $(CXXFLAGS) $(RAYLIB_CFLAGS) $(DEPFLAGS) -c $< -o $@

$(BUILD_DIR)/obj/%.o: %.cpp
	@$(call MKDIR,$(patsubst %/,%,$(dir $@)))
	$(CXX) $(CXXFLAGS) $(DEPFLAGS) -c $< -o $@

clean:
	@$(call RMDIR,build)

help:
	@echo make                 build everything in debug mode
	@echo make test            build and run the tests
	@echo make run             build and run the scenario runner
	@echo make BUILD=release   optimized -O3 build in build/release/
	@echo make app             build the raylib app
	@echo make clean           delete build/
	@echo options: BUILD=debug/release  SAN=0/1  STATIC=0/1  CXX=clang++  ARGS="..."  RAYLIB_PATH=...

# Header dependency tracking: editing a .h rebuilds whatever includes it.
-include $(CORE_OBJS:.o=.d) $(RUNNER_OBJS:.o=.d) $(APP_OBJS:.o=.d) $(TEST_OBJS:.o=.d)