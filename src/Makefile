CXX      = g++
CXXFLAGS = -O1 -Wall -I.
LDLIBS   = -liio -lfftw3 -lm -lpthread

SRCS = kal.cc usrp_source.cc fcch_detector.cc circular_buffer.cc \
       offset.cc c0_detect.cc arfcn_freq.cc util.cc
OBJS = $(SRCS:.cc=.o)

kal: $(OBJS)
	$(CXX) -o $@ $(OBJS) $(LDLIBS)

%.o: %.cc
	$(CXX) $(CXXFLAGS) -c $<

clean:
	rm -f kal $(OBJS)
