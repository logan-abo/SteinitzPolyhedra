CXX ?= g++
EIGEN_PATH ?= /usr/include/eigen3

objects = bin/main_test.o bin/Scene.o bin/DCEL.o bin/Face.o bin/HalfEdge.o bin/Vertex.o \
          bin/ObjectViewer.o bin/SimpleGraph.o bin/PlanarEmbedding.o \
          bin/Circle.o bin/CirclePacking.o bin/PackingDisplay.o

bin/steinitz: $(objects)
	$(CXX) $(LDFLAGS) $^ -o $@

bin/main_test.o: main_test.cpp
bin/Scene.o: Viewer/Scene.cpp
bin/DCEL.o bin/Face.o bin/HalfEdge.o bin/Vertex.o bin/ObjectViewer.o: bin/%.o: DCEL/Implementations/%.cpp
bin/SimpleGraph.o bin/PlanarEmbedding.o: bin/%.o: Graphs/Implementations/%.cpp
bin/Circle.o bin/CirclePacking.o bin/PackingDisplay.o: bin/%.o: Circle\ Packing/Implementations/%.cpp

bin:
	mkdir -p bin

$(objects): | bin
	$(CXX) -std=c++17 $(CPPFLAGS) $(CXXFLAGS) -MMD -MP -I"$(EIGEN_PATH)" -c "$<" -o "$@"

-include $(objects:.o=.d)

.PHONY: export
export: bin/steinitz
	./bin/steinitz --export bin/steinitz.html
