MODULE   = main
SRCS     = $(wildcard *.cpp)
OBJS     = $(SRCS:.cpp=.o)

SYSTEMC ?= /deps/systemc
ROS_DIR ?= /opt/ros/noetic
EXTRA_LIBS = -L$(SYSTEMC)/lib-linux64 -L$(ROS_DIR)/lib -Wl,-rpath,$(ROS_DIR)/lib \
             -lroscpp -lrosconsole -lrostime -lroscpp_serialization

include ../../Makefile.defs

INCDIR += -I$(SYSTEMC)/include -I$(ROS_DIR)/include
CFLAGS += -DFORSYDE_INTROSPECTION
