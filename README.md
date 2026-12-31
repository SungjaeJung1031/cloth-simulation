# cloth-simulation

A cloth made of points and springs, in C++20. Companion code for the
[Scientific Computing](https://sungjaejung1031.github.io/blog/scientific-computing/) posts, which also have an
interactive demo.

| Topic | Code | Post |
|---|---|---|
| Points, springs, time steps, collisions | [`cloth.hpp`](include/cloth/cloth.hpp), [`vec3.hpp`](include/cloth/vec3.hpp), [`stability.cpp`](apps/stability.cpp) | [Cloth from points and springs](https://sungjaejung1031.github.io/blog/scientific-computing/mass-spring-cloth) |

## Build and test

```sh
cmake -S . -B build
cmake --build build
ctest --test-dir build --output-on-failure
```

`build/stability` measures the largest time step, the stretch of a hanging cloth and the time for one step. It takes
several minutes.

## Sources

- X. Provot, "Deformation Constraints in a Mass-Spring Model to Describe Rigid Cloth Behavior", Graphics Interface 1995
- D. Baraff and A. Witkin, "Large Steps in Cloth Simulation", SIGGRAPH 1998

MIT license.
