CFLAGS = -O3 -shared -fPIC

# make: optimized for this CPU (~8% faster here, may crash on another CPU -> not committed)
libsolver_native.so: solver.c
	cc $(CFLAGS) -march=native -o $@ $<

# make portable: runs on any x86-64 Linux (committed)
portable: libsolver.so

libsolver.so: solver.c
	cc $(CFLAGS) -o $@ $<

clean:
	rm -f libsolver_native.so

.PHONY: portable clean
