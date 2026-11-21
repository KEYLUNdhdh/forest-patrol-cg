#include <glad/gl.h>
#include <GLFW/glfw3.h>
#include <iostream>
int main() {
    if (!glfwInit()) { std::cerr << "GLFW init failed\n"; return 1; }
    glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 3);
    glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 3);
    glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_CORE_PROFILE);
    GLFWwindow* window = glfwCreateWindow(800, 600, "OpenGL 环境测试", nullptr, nullptr);
    if (!window) { glfwTerminate(); return 1; }
    glfwMakeContextCurrent(window);
    if (!gladLoadGL((GLADloadfunc)glfwGetProcAddress)) { std::cerr << "GLAD load failed\n"; return 1; }
    std::cout << "OpenGL: " << glGetString(GL_VERSION) << "\n";
    while (!glfwWindowShouldClose(window)) {
        glClearColor(0.1f, 0.2f, 0.35f, 1.0f); glClear(GL_COLOR_BUFFER_BIT);
        glfwSwapBuffers(window); glfwPollEvents();
    }
    glfwDestroyWindow(window); glfwTerminate(); return 0;
}
