MODULE      = main
SRCS        = $(wildcard *.cpp)
OBJS        = $(SRCS:.cpp=.o)

SYSTEMC    ?= /deps/systemc
SFF        ?= ../../../src
TARGET_ARCH = linux64

CC      = g++
CFLAGS  = -Wall -O0 -std=c++17 -DFORSYDE_INTROSPECTION -DFORSYDE_SELF_REPORTING
INCDIR  = -I. -I$(SFF) -I$(SYSTEMC)/include
LIBDIR  = -L$(SYSTEMC)/lib-$(TARGET_ARCH)
LIBS    = -lm -lsystemc

EXE     = $(MODULE).x

.PHONY: clean

$(EXE): $(OBJS)
	$(CC) $(CFLAGS) $(INCDIR) $(LIBDIR) -o $@ $(OBJS) $(LIBS)

%.o: %.cpp
	$(CC) $(CFLAGS) $(INCDIR) -c -o $@ $<

clean:
	-rm -f $(OBJS) $(EXE) gen/*.xml gen/*.dot
