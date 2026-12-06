#include "window.h"

#include "image/cpu_image.h"

Window::Window(const GlfwContext&, uint32_t width, uint32_t height, std::string_view title)
    :   m_width(width), m_height(height), m_title(title) {
    LOG_METHOD();

    logger().log() << "GLFW version: " << clr(glfwGetVersionString(), "#ffaa2c") << "\n";

    glfwWindowHint(GLFW_CLIENT_API, GLFW_NO_API);
    glfwWindowHint(GLFW_RESIZABLE, GLFW_TRUE);

    m_window = glfwCreateWindow(
        static_cast<int>(width),
        static_cast<int>(height),
        this->m_title.c_str(),
        nullptr,
        nullptr
    );

    glfwSetWindowUserPointer(m_window, this);
    glfwSetFramebufferSizeCallback(m_window, resize_callback);
    glfwSetWindowFocusCallback(m_window, focus_callback);
    glfwSetCursorPosCallback(m_window, mouse_callback);
    glfwSetMouseButtonCallback(m_window, mouse_button_callback);
    glfwSetScrollCallback(m_window, scroll_callback);

    logger().check(m_window, "Failed to create GLFW window");
}

Window::~Window() noexcept {
    destroy();
}

void Window::destroy() noexcept {
    if (m_window) {
        glfwDestroyWindow(m_window);
        m_window = nullptr;
    }
}

Window::Window(Window&& other) noexcept
    :   m_window(std::exchange(other.m_window, nullptr)),
        m_width(std::exchange(other.m_width, 0)),
        m_height(std::exchange(other.m_height, 0)),
        m_title(std::move(other.m_title)),
        is_window_resized(std::exchange(other.is_window_resized, false)) {}

Window& Window::operator=(Window&& other) noexcept {
    if (this != &other) {
        destroy();

        m_window = std::exchange(other.m_window, nullptr);
        m_width = std::exchange(other.m_width, 0);
        m_height = std::exchange(other.m_height, 0);
        m_title = std::move(other.m_title);
        is_window_resized = std::exchange(other.is_window_resized, false);
    }

    return *this;
}

GLFWwindow* Window::handle() const { 
    return m_window; 
}

bool Window::should_close() const {
    // LOG_METHOD();
    return glfwWindowShouldClose(m_window);
}

bool Window::key_down(int glfw_key) const noexcept {
    return glfwGetKey(m_window, glfw_key) == GLFW_PRESS;
}

void Window::poll_events() const {
    // LOG_METHOD();
    glfwPollEvents();
}

void Window::disable_cursor() {
    LOG_METHOD();
    glfwSetInputMode(m_window, GLFW_CURSOR, GLFW_CURSOR_DISABLED);
    m_mouse_state.mode = MouseMode::DISABLED;
}

void Window::hide_cursor() {
    LOG_METHOD();
    glfwSetInputMode(m_window, GLFW_CURSOR, GLFW_CURSOR_HIDDEN);
    m_mouse_state.mode = MouseMode::HIDDEN;
}

void Window::show_cursor() {
    LOG_METHOD();
    glfwSetInputMode(m_window, GLFW_CURSOR, GLFW_CURSOR_NORMAL);
    m_mouse_state.mode = MouseMode::NORMAL;
}

void Window::set_icon(const std::filesystem::path& path) {
    CpuImage icon = CpuImage::load_rgba8_image(path, VK_FORMAT_R8G8B8A8_SRGB, false);

    GLFWimage glfw_image{};
    glfw_image.width = static_cast<int>(icon.extent().width);
    glfw_image.height = static_cast<int>(icon.extent().height);
    glfw_image.pixels = icon.image_data().data();

    glfwSetWindowIcon(m_window, 1, &glfw_image);
}

uint32_t Window::width() const noexcept {
    return m_width;
}

uint32_t Window::height() const noexcept {
    return m_height;
}

const std::string& Window::title() const noexcept {
    return m_title;
}

MouseState Window::mouse_state() const noexcept {
    return m_mouse_state;
}

double Window::consume_scroll_y() noexcept {
    return std::exchange(m_mouse_state.scroll_y, 0.0);
}

void Window::wait_until_framebuffer_available() {
    LOG_METHOD();

    int width = 0;
    int height = 0;

    glfwGetFramebufferSize(m_window, &width, &height);

    while (width == 0 || height == 0) {
        glfwWaitEvents();
        glfwGetFramebufferSize(m_window, &width, &height);
    }
}

void Window::resize_callback(GLFWwindow* handle, int width, int height) {
    LOG_NAMED("Window");

    Window* window = static_cast<Window*>(glfwGetWindowUserPointer(handle));
    window->m_width = width;
    window->m_height = height;
    window->is_window_resized = true;
}

void Window::focus_callback(GLFWwindow* handle, int focused) {
    auto* window = static_cast<Window*>(glfwGetWindowUserPointer(handle));
    if (!focused && window && window->m_mouse_state.mode == MouseMode::DISABLED) {
        window->show_cursor();
    }
}

void Window::mouse_callback(GLFWwindow* handle, double xpos, double ypos) {
    LOG_NAMED("Window");
    Window* window = static_cast<Window*>(glfwGetWindowUserPointer(handle));
    if (!window) return;

    window->m_mouse_state.x = xpos;
    window->m_mouse_state.y = ypos;
    window->m_mouse_state.initialized = true;
}

void Window::mouse_button_callback(GLFWwindow* handle, int button, int action, int mods) {
    LOG_NAMED("Window");
    Window* window = static_cast<Window*>(glfwGetWindowUserPointer(handle));
    if (!window) return;

    switch (button) {
        case GLFW_MOUSE_BUTTON_LEFT:   window->m_mouse_state.left_pressed   = (action == GLFW_PRESS); break;
        case GLFW_MOUSE_BUTTON_RIGHT:  window->m_mouse_state.right_pressed  = (action == GLFW_PRESS); break;
        case GLFW_MOUSE_BUTTON_MIDDLE: window->m_mouse_state.middle_pressed = (action == GLFW_PRESS); break;
        default: break;
    }
}

void Window::scroll_callback(GLFWwindow* handle, double xoffset, double yoffset) {
    LOG_NAMED("Window");
    Window* window = static_cast<Window*>(glfwGetWindowUserPointer(handle));
    if (!window) return;

    window->m_mouse_state.scroll_x += xoffset;
    window->m_mouse_state.scroll_y += yoffset;
}
