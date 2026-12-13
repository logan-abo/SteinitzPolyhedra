# ==========================================
# Project Settings
# ==========================================

TARGET_EXEC := steinitz

# Compiler
CXX ?= g++

# Prefer the WSL checkout when available, otherwise use libeigen3-dev.
EIGEN_PATH ?= $(if $(wildcard /mnt/c/eigen-5.0.0/Eigen/Core),/mnt/c/eigen-5.0.0,/usr/include/eigen3)

# Compiler Flags
CXXFLAGS ?= -Wall -Wextra -g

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
OBJS := $(SRCS:%.cpp=$(OBJ_DIR)/%.o)
TEST_OBJS := $(OBJ_DIR)/test/herschel.o $(OBJ_DIR)/test/random.o

# Auto-discover "Interfaces" folders for headers
INC_DIRS := $(shell find $(SRC_DIR) -type d -name "Interfaces")
INC_DIRS += $(SRC_DIR)

# Add -I prefix
INC_FLAGS := $(addprefix -I,$(INC_DIRS))

# ==========================================
# Build Rules
# ==========================================

all: $(BIN_DIR)/$(TARGET_EXEC)

test: $(BIN_DIR)/$(TARGET_EXEC) $(BIN_DIR)/random
	$< --headless
	$(BIN_DIR)/random --headless

herschel: $(BIN_DIR)/$(TARGET_EXEC)
	$<

random: $(BIN_DIR)/random
	$<

export: $(BIN_DIR)/$(TARGET_EXEC)
	$< --export steinitz.html

$(BIN_DIR)/$(TARGET_EXEC): $(OBJS) $(OBJ_DIR)/test/herschel.o
$(BIN_DIR)/random: $(OBJS) $(OBJ_DIR)/test/random.o

$(BIN_DIR)/$(TARGET_EXEC) $(BIN_DIR)/random:
	@mkdir -p $(dir $@)
	@echo "Linking $@"
	$(CXX) $^ -o $@ $(LDFLAGS)

$(OBJ_DIR)/%.o: %.cpp
	@mkdir -p $(dir $@)
	@echo "Compiling $<"
	$(CXX) -std=c++17 $(CPPFLAGS) $(CXXFLAGS) -MMD -MP -I"$(EIGEN_PATH)" $(INC_FLAGS) -c $< -o $@

clean:
	@echo "Cleaning..."
	rm -rf $(OBJ_DIR) $(BIN_DIR)
	rm -f out/steinitz.html

-include $(OBJS:.o=.d) $(TEST_OBJS:.o=.d)

.PHONY: all clean test herschel random export
