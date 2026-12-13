# ==========================================
# Project Settings
# ==========================================

TARGET_EXEC := steinitz_solver

# Compiler
CXX := g++

# Prefer the WSL checkout when available, otherwise use libeigen3-dev.
EIGEN_PATH ?= $(if $(wildcard /mnt/c/eigen-5.0.0/Eigen/Core),/mnt/c/eigen-5.0.0,/usr/include/eigen3)

# Compiler Flags
# -I$(EIGEN_PATH) adds your Windows folder to the include path
CXXFLAGS := -std=c++17 -Wall -Wextra -g -MMD -MP -I$(EIGEN_PATH)

# Linker Flags
# Since you installed SFML via apt, Linux knows where the libs are.
LDFLAGS  := -lsfml-graphics -lsfml-window -lsfml-system

# ==========================================
# Directory Layout
# ==========================================

SRC_DIR := src
OBJ_DIR := obj
BIN_DIR := bin

# ==========================================
# Automated Discovery
# ==========================================

# Find all .cpp files
SRCS := $(shell find $(SRC_DIR) -name "*.cpp")

# Create Object list
OBJS := $(SRCS:$(SRC_DIR)/%.cpp=$(OBJ_DIR)/%.o)
HERSCHEL_OBJS := $(filter-out $(OBJ_DIR)/main_test.o,$(OBJS)) $(OBJ_DIR)/tests/herschel.o

# Auto-discover "Interfaces" folders for headers
INC_DIRS := $(shell find $(SRC_DIR) -type d -name "Interfaces")
INC_DIRS += $(SRC_DIR)

# Add -I prefix
INC_FLAGS := $(addprefix -I,$(INC_DIRS))

# ==========================================
# Build Rules
# ==========================================

all: $(BIN_DIR)/$(TARGET_EXEC)

test: $(BIN_DIR)/herschel
	$< --headless

herschel: $(BIN_DIR)/herschel
	$<

$(BIN_DIR)/herschel: $(HERSCHEL_OBJS)
	@mkdir -p $(dir $@)
	$(CXX) $^ -o $@ $(LDFLAGS)

$(OBJ_DIR)/tests/%.o: tests/%.cpp
	@mkdir -p $(dir $@)
	$(CXX) $(CXXFLAGS) $(INC_FLAGS) -c $< -o $@

$(BIN_DIR)/$(TARGET_EXEC): $(OBJS)
	@mkdir -p $(dir $@)
	@echo "Linking $@"
	$(CXX) $(OBJS) -o $@ $(LDFLAGS)

$(OBJ_DIR)/%.o: $(SRC_DIR)/%.cpp
	@mkdir -p $(dir $@)
	@echo "Compiling $<"
	$(CXX) $(CXXFLAGS) $(INC_FLAGS) -c $< -o $@

clean:
	@echo "Cleaning..."
	rm -rf $(OBJ_DIR) $(BIN_DIR)

-include $(OBJS:.o=.d) $(OBJ_DIR)/tests/herschel.d

.PHONY: all clean test herschel
