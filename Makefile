# -------- User-configurable --------
TARGET        ?= topology_optimizer
BUILD         ?= release

SRC_DIR       := src
BUILD_ROOT    := build
BUILD_DIR     := $(BUILD_ROOT)/$(BUILD)

EIGEN_DIR     := thirdparty/eigen-5.0.1
MCIGRAPH_DIR  := thirdparty/MCIGraph_lib
RAYLIB_DIR    := $(MCIGRAPH_DIR)/thirdparty/raylib-5.0/src

# -------- Tools --------
CXX           := g++

# -------- OS & shell helpers --------
ifeq ($(OS),Windows_NT)
  SHELL       := cmd.exe
  .SHELLFLAGS := /C
  TARGET_EXT  := .exe
  define MKDIR
    if not exist "$(subst /,\,$(1))" mkdir "$(subst /,\,$(1))"
  endef
  RMDIR       := rmdir /S /Q
  LDFLAGS     := -L$(RAYLIB_DIR) -static -static-libgcc -static-libstdc++
  LDLIBS      := -lraylib -lgdi32 -lwinmm -lopengl32 -lpthread
else
  TARGET_EXT  :=
  define MKDIR
    mkdir -p "$(1)"
  endef
  RMDIR       := rm -rf
  UNAME_S     := $(shell uname -s)
  ifeq ($(UNAME_S),Darwin)
    LDFLAGS   :=
    LDLIBS    := -lraylib -framework OpenGL -framework Cocoa -framework IOKit -framework CoreVideo
  else
    LDFLAGS   :=
    LDLIBS    := -lraylib -lGL -lm -lpthread -ldl -lrt -lX11
  endif
endif

# -------- Sources & outputs --------
rwildcard     = $(foreach d,$(wildcard $(1:=/*)),$(call rwildcard,$d,$2) $(filter $(subst *,%,$2),$d))
SRCS          := $(call rwildcard,$(SRC_DIR),*.cpp)
OBJS          := $(patsubst $(SRC_DIR)/%.cpp,$(BUILD_DIR)/%.o,$(SRCS))
DEPS          := $(OBJS:.o=.d)
OUT           := $(BUILD_DIR)/$(TARGET)$(TARGET_EXT)

# -------- Flags (per assignment requirements) --------
CXXFLAGS      := -Wall -Werror -Wno-error=sign-compare -Wno-error=narrowing -std=c++17
INCLUDES      := -I$(SRC_DIR) -isystem $(EIGEN_DIR) -isystem $(MCIGRAPH_DIR) -isystem $(RAYLIB_DIR)

ifeq ($(BUILD),release)
  CXXFLAGS    += -O2
else ifeq ($(BUILD),debug)
  CXXFLAGS    += -O0 -g -DDEBUG
else
  $(error Unknown BUILD=$(BUILD). Use BUILD=release or BUILD=debug)
endif

# -------- Targets --------
.PHONY: all release debug run clean where

all: $(OUT)

$(OUT): $(OBJS)
	@$(call MKDIR,$(dir $@))
	$(CXX) $(OBJS) $(LDFLAGS) $(LDLIBS) -o $@

$(BUILD_DIR)/%.o: $(SRC_DIR)/%.cpp
	@$(call MKDIR,$(dir $@))
	$(CXX) $(CXXFLAGS) $(INCLUDES) -MMD -MP -c $< -o $@

-include $(DEPS)

release:
	$(MAKE) BUILD=release

debug:
	$(MAKE) BUILD=debug

run: all
	"$(OUT)"

clean:
	-$(RMDIR) $(BUILD_ROOT)

where:
	@echo $(OUT)
