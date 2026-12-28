# Pickle2D

Pickle2D is a hobby open-source project made with C++.

---

## How to Use (In Your Own Project)

If you want to use Pickle2D in your own project, you can simply copy the entire `src` folder into your project.

For example, you can create a folder called `thirdparty` inside your project and place the `src` folder inside it. You can then rename the copied `src` folder to `Pickle2D` or whatever name you prefer.

Your project structure would look something like this:

```text
YourProject/
├── CMakeLists.txt
├── src/
├── thirdparty/
│   └── Pickle2D/
│       ├── CMakeLists.txt
│       ├── World.cpp
│       ├── World.h
│       └── ...
└── ...
```

### CMake Integration

Assuming you renamed the copied `src` folder to `Pickle2D` and kept its original `CMakeLists.txt`, you can integrate it into your project using the following steps:

**1. Add Pickle2D as a subdirectory in your own `CMakeLists.txt`:**

```cmake
add_subdirectory(thirdparty/Pickle2D)
```

**2. Link the Pickle2D library to your executable:**

```cmake
target_link_libraries(YourProject PRIVATE Pickle2D)
```

That's it! CMake will configure and build Pickle2D as part of your own project.

### Other Build Systems

If you're using a different build system, you can integrate the source files manually using your own build configuration.

---

## How to Build the Project

Make sure you have CMake and a compatible C++ compiler installed.

To configure and build the project using CMake:

### Debug

```powershell
cmake -S . -B build
cmake --build build --config Debug
```

### Release

```powershell
cmake -S . -B build-release
cmake --build build-release --config Release
```

The demo executable will be generated in the corresponding build directory.

---

## Project Structure

### Source Code

The `src` folder contains the actual physics library source code.

### Demo

The `demo` folder contains a demo of what the project looks like, which you can check out for reference.

### Thirdparty

The `thirdparty` folder contains the external libraries used in the project demo.

### Assets

The `assets` folder contains shaders made for rendering physics objects in the `demo` folder.