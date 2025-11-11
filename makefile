CC = clang++
CFLAGS = -std=c++20 -Wall -Wextra -Wno-deprecated-copy -Wno-missing-braces \
-Wno-unused-parameter -Wno-sign-compare -Wno-inconsistent-missing-override \
-Wno-unused-but-set-variable -Wno-unused-private-field -Wno-unused-const-variable
INCLUDE = . /opt/homebrew/opt/libpng/include
LDFLAGS = -L/opt/homebrew/lib -lpng -framework OpenGL -framework Cocoa \
-framework IOKit -framework CoreVideo

all: demo

demo: raycast_demo.cpp ./olcPixelGameEngine.h
	$(CC) $(CFLAGS) -O3 \
	-I. -I/opt/homebrew/opt/libpng/include \
	raycast_demo.cpp -o raycast_demo -L/opt/homebrew/lib -lpng \
	-framework OpenGL -framework GLUT -framework Cocoa -framework IOKit -framework CoreVideo

debug: raycast_demo.cpp ./olcPixelGameEngine.h
	$(CC) $(CFLAGS) -g -DDEBUG=1 \
	-I. -I/opt/homebrew/opt/libpng/include \
	raycast_demo.cpp -o raycast_demo -L/opt/homebrew/lib -lpng \
	-framework OpenGL -framework GLUT -framework Cocoa -framework IOKit -framework CoreVideo

clean:
	rm -f raycast_demo
