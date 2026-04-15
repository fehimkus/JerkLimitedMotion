#include <random>
#include <thread>
#include <atomic>
#include <iostream>
#include <vector>
#include <algorithm>
#include "imgui.h"
#include "imgui_impl_glfw.h"
#include "imgui_impl_opengl3.h"
#include "implot.h"
#include <GLFW/glfw3.h>
#include "profiler.h"
#include "periodic.h"

// Global variables
Profiler profiler;
std::atomic<bool> is_running{false};
std::atomic<double> deltaTime{0.0};
unsigned int cycle_time_us = 100'000; // 100 ms default
double prev_cycle_time = 0.0;
const double tolerance = 0.003;


std::vector<float> time_data, position_data, velocity_data, acceleration_data;
constexpr int MAX_DATA_POINTS = 100000;
float current_time = 0.0f;

// Window constants
constexpr int WINDOW_WIDTH = 1200;
constexpr int WINDOW_HEIGHT = 800;

// Random number generator
std::random_device rd;
std::mt19937 gen(rd());
std::uniform_real_distribution<double> posDist(-10.0, 10.0);

// Random delay between motions (milliseconds)
std::uniform_int_distribution<int> delayDist(100, 3000);

// Constrained random parameter ranges
// Hierarchy: vel <= min(acc, decc) <= jerk
static double rnd_jerk_min = 300.0, rnd_jerk_max = 1000.0;
static double rnd_acc_min = 30.0;   // max capped by jerk
static double rnd_decc_min = 30.0;  // max capped by jerk
static double rnd_vel_min = 1.0;    // max capped by min(acc, decc)
static double rnd_pos_min = -10.0, rnd_pos_max = 10.0;
static int rnd_delay_min = 100, rnd_delay_max = 3000;


// Function to calculate plot bounds based on input parameters
void calculatePlotBounds(double &pos_min, double &pos_max,
                         double &vel_min, double &vel_max,
                         double &acc_min, double &acc_max)
{
    // Position bounds - based on target position with margin
    pos_min = std::min(0.0, profiler.TargetPosition) - 1.0;
    pos_max = std::max(0.0, profiler.TargetPosition) + 1.0;
    if (pos_min == pos_max)
    {
        pos_min -= 1.0;
        pos_max += 1.0;
    }

    // Velocity bounds - based on max velocity with margin
    vel_min = -profiler.MaxVelocity * 0.1; // Allow small negative for deceleration
    vel_max = profiler.MaxVelocity * 1.1;  // 10% margin

    // Acceleration bounds - based on max acceleration/deceleration with margin
    acc_min = -profiler.MaxDeceleration * 1.1; // 10% margin for deceleration
    acc_max = profiler.MaxAcceleration * 1.1;  // 10% margin for acceleration
}


// ESKİ YAPIDAKİ TRAJECTORY GENERATION MANTIĞI
void *positionGenerator()
{
    double discreteTime{};

    discreteTime = static_cast<double>(std::chrono::duration_cast<std::chrono::microseconds>(std::chrono::high_resolution_clock::now() - profiler.begin).count()) * 1e-6f;

    deltaTime = discreteTime - prev_cycle_time;

    switch (profiler.stage)
    {
    case 10: // Accelerate with jerk ------- until max acceleration reached
        if (profiler.CurrentAcceleration >= profiler.a11)
        {
            profiler.CurrentAcceleration = profiler.a11;
            profiler.stage = 20;
        }
        else
        {
            profiler.CurrentAcceleration += profiler.Jerk * deltaTime;
            profiler.CurrentVelocity += profiler.CurrentAcceleration * deltaTime;
        }
        break;

    case 20: // Constant acceleration ------- until enough distance for ramp down
        if (profiler.CurrentVelocity >= profiler.v12)
        {
            profiler.stage = 30;
        }
        else
        {
            profiler.CurrentVelocity += profiler.CurrentAcceleration * deltaTime;
        }
        break;

    case 30: // Ramp down acceleration ------- until max velocity reached
        if (profiler.CurrentAcceleration <= 0)
        {
            profiler.CurrentAcceleration = 0;
            profiler.stage = 40;
        }
        else
        {
            profiler.CurrentAcceleration -= profiler.Jerk * deltaTime;
            profiler.CurrentVelocity += profiler.CurrentAcceleration * deltaTime;
        }
        break;

    case 40: // Cruise
        if ((fabs(profiler.TargetPosition - profiler.CurrentPosition)) <= (profiler.x21 + profiler.x22 + profiler.x23))
        {
            profiler.stage = 50;
        }
        break;

    case 50: // Begin deceleration
        if (fabs(profiler.CurrentAcceleration) > fabs(profiler.a21))
        {
            profiler.CurrentAcceleration = profiler.a21;
            profiler.stage = 60;
        }
        else
        {
            profiler.CurrentAcceleration -= profiler.Jerk * deltaTime;
            profiler.CurrentVelocity += profiler.CurrentAcceleration * deltaTime;
        }
        break;

    case 60: // Constant deceleration
        if (profiler.CurrentVelocity <= profiler.v22)
        {
            profiler.stage = 70;
        }
        else
        {
            profiler.CurrentVelocity += profiler.CurrentAcceleration * deltaTime;
        }
        break;

    case 70: // End deceleration ramp
    {
        if ((std::fabs(profiler.CurrentPosition) >= std::fabs(profiler.TargetPosition)) ||
            (profiler.CurrentVelocity < 0.0f))
        {
            profiler.CurrentVelocity = 0;
            profiler.CurrentAcceleration = 0;
            profiler.CurrentPosition = profiler.TargetPosition;
            profiler.stage = 0;
        }
        else
        {
            profiler.CurrentAcceleration += profiler.Jerk * deltaTime;
            profiler.CurrentVelocity += profiler.CurrentAcceleration * deltaTime;
        }
    }
    break;

    case 0:
        // Idle state - motion completed
        break;

    default:
        break;
    }

    profiler.CurrentPosition += profiler.CurrentVelocity * deltaTime * profiler.direction;

    prev_cycle_time = discreteTime;
    return nullptr;
}


void startMotion()
{
    is_running = true;

    // ESKİ YAPIDAKİ PROFİL HESAPLAMA
    profiler.TargetDistance = std::fabs(profiler.TargetPosition - profiler.CurrentPosition);
    profiler.direction = (profiler.TargetPosition - profiler.CurrentPosition < 0) ? -1 : 1;
    profiler.CalculatePositionProfile();
    profiler.begin = std::chrono::high_resolution_clock::now();
    profiler.stage = 10;
    prev_cycle_time = 0.0;
    deltaTime = 0.0;
    std::cout << "Motion started - Target: " << profiler.TargetPosition << std::endl;
}

void stopMotion()
{
    is_running = false;
    profiler.stage = 0;
    std::cout << "Motion stopped" << std::endl;
}

void resetData()
{
    time_data.clear();
    position_data.clear();
    velocity_data.clear();
    acceleration_data.clear();
    current_time = 0.0f;
    profiler.CurrentPosition = 0.0;
    profiler.CurrentVelocity = 0.0;
    profiler.CurrentAcceleration = 0.0;
    prev_cycle_time = 0.0;
    deltaTime = 0.0;
}


void randomizeParameters()
{
    // Random delay then trigger new motion regardless of current state
    int delay_ms = std::uniform_int_distribution<int>(rnd_delay_min, rnd_delay_max)(gen);
    std::this_thread::sleep_for(std::chrono::milliseconds(delay_ms));

    if (!is_running) return;

    // Generate constrained random parameters: vel <= min(acc, decc) <= jerk
    double jerk = std::uniform_real_distribution<double>(rnd_jerk_min, rnd_jerk_max)(gen);
    double acc_max_val = jerk * 0.8;
    double acc = std::uniform_real_distribution<double>(rnd_acc_min, std::max(rnd_acc_min, acc_max_val))(gen);
    double decc = std::uniform_real_distribution<double>(rnd_decc_min, std::max(rnd_decc_min, acc_max_val))(gen);
    double vel_max_val = std::min(acc, decc);
    double vel = std::uniform_real_distribution<double>(rnd_vel_min, std::max(rnd_vel_min, vel_max_val))(gen);

    profiler.Jerk = jerk;
    profiler.MaxAcceleration = acc;
    profiler.MaxDeceleration = decc;
    profiler.MaxVelocity = vel;
    profiler.TargetPosition = std::uniform_real_distribution<double>(rnd_pos_min, rnd_pos_max)(gen);

    // Start new profile from current state (interrupt if moving)
    profiler.TargetDistance = std::fabs(profiler.TargetPosition - profiler.CurrentPosition);
    profiler.direction = (profiler.TargetPosition - profiler.CurrentPosition < 0) ? -1 : 1;
    profiler.CalculatePositionProfile();
    profiler.begin = std::chrono::high_resolution_clock::now();
    prev_cycle_time = 0.0;
    deltaTime = 0.0;
    profiler.stage = 10;
}

// Periodic task - runs in separate thread
void my_task()
{
    if (!is_running) return;

    if (profiler.stage != 0)
        positionGenerator();

    // Always record data while running so graphs keep scrolling
    current_time += (float)(deltaTime.load());

    time_data.push_back(current_time);
    position_data.push_back((float)profiler.CurrentPosition);
    velocity_data.push_back((float)profiler.CurrentVelocity);
    acceleration_data.push_back((float)profiler.CurrentAcceleration);

    // Keep data size manageable
    if (time_data.size() > MAX_DATA_POINTS)
    {
        time_data.erase(time_data.begin());
        position_data.erase(position_data.begin());
        velocity_data.erase(velocity_data.begin());
        acceleration_data.erase(acceleration_data.begin());
    }
}



// Function to draw reference lines using ImPlot's native functions
void drawReferenceLine(double value, const ImVec4 &color)
{
    double x_min = ImPlot::GetPlotLimits().X.Min;
    double x_max = ImPlot::GetPlotLimits().X.Max;

    float y_value = (float)value;
    float x_values[2] = {(float)x_min, (float)x_max};
    float y_values[2] = {y_value, y_value};

    ImPlot::SetNextLineStyle(color, 2.0f);
    ImPlot::PlotLine("##ref", x_values, y_values, 2);
}

int main()
{
    // Initial profiler values
    profiler.TargetPosition = 7.901;
    profiler.MaxVelocity = 28.000;
    profiler.MaxAcceleration = 77.0;
    profiler.MaxDeceleration = 113.0;
    profiler.Jerk = 876.0;

    profiler.CurrentPosition = 0.0;
    profiler.CurrentVelocity = 0.0;
    profiler.CurrentAcceleration = 0.0;
    profiler.stage = 0;
    static std::thread rnd_thread;
    static std::atomic<bool> rnd_thread_active{false};

    // Initialize GLFW
    if (!glfwInit())
    {
        std::cerr << "Failed to initialize GLFW" << std::endl;
        return -1;
    }

    // Daha uyumlu OpenGL sürümü
    glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 3);
    glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 2);
    glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_CORE_PROFILE);
    glfwWindowHint(GLFW_OPENGL_FORWARD_COMPAT, GL_TRUE); // macOS için

    // Create window with fixed size
    GLFWwindow *window = glfwCreateWindow(WINDOW_WIDTH, WINDOW_HEIGHT,
                                          "Motion Control System", NULL, NULL);

    // Pencere oluşturulamazsa daha düşük OpenGL sürümü dene
    if (!window)
    {
        std::cout << "Failed to create window with OpenGL 3.2, trying compatible mode..." << std::endl;

        // Reset window hints
        glfwDefaultWindowHints();
        glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 2);
        glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 1);

        window = glfwCreateWindow(WINDOW_WIDTH, WINDOW_HEIGHT,
                                  "Motion Control System", NULL, NULL);
    }

    if (!window)
    {
        std::cerr << "Failed to create GLFW window" << std::endl;
        glfwTerminate();
        return -1;
    }

    glfwMakeContextCurrent(window);
    glfwSwapInterval(1); // Enable vsync

    // Setup Dear ImGui context
    IMGUI_CHECKVERSION();
    ImGui::CreateContext();
    ImPlot::CreateContext();
    ImGuiIO &io = ImGui::GetIO();
    (void)io;

    // Setup style
    ImGui::StyleColorsDark();
    {
        ImGuiStyle& s = ImGui::GetStyle();
        s.FrameRounding = 4.0f;
        s.GrabRounding = 4.0f;
        s.WindowRounding = 0.0f;
        s.FramePadding = ImVec2(6, 4);
        s.ItemSpacing = ImVec2(8, 4);
    }

    // GLSL version detection
    const char *glsl_version = "#version 150";
    if (glfwGetWindowAttrib(window, GLFW_CONTEXT_VERSION_MAJOR) == 2)
    {
        glsl_version = "#version 120";
    }

    std::cout << "Using GLSL version: " << glsl_version << std::endl;

    // Setup Platform/Renderer backends
    if (!ImGui_ImplGlfw_InitForOpenGL(window, true))
    {
        std::cerr << "Failed to initialize ImGui GLFW backend" << std::endl;
        return -1;
    }

    if (!ImGui_ImplOpenGL3_Init(glsl_version))
    {
        std::cerr << "Failed to initialize ImGui OpenGL3 backend" << std::endl;
        return -1;
    }

    // AYRI THREAD'DE PERIODIC TASK BAŞLAT
    std::thread periodic_thread([&]()
                                {
        update_period(cycle_time_us);
        run_periodic(my_task); });
    periodic_thread.detach();

    std::cout << "Application started successfully!" << std::endl;

    // Main loop
    while (!glfwWindowShouldClose(window))
    {
        // Poll events
        glfwPollEvents();

        // Start Dear ImGui frame
        ImGui_ImplOpenGL3_NewFrame();
        ImGui_ImplGlfw_NewFrame();
        ImGui::NewFrame();

        // Calculate plot bounds based on current input parameters
        double pos_min, pos_max, vel_min, vel_max, acc_min, acc_max;
        calculatePlotBounds(pos_min, pos_max, vel_min, vel_max, acc_min, acc_max);

        // Main control window - left side
        ImGui::SetNextWindowPos(ImVec2(0, 0));
        ImGui::SetNextWindowSize(ImVec2(400, WINDOW_HEIGHT));
        if (ImGui::Begin("Control Panel", nullptr,
                         ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoMove |
                             ImGuiWindowFlags_NoCollapse))
        {
            // --- Status Bar ---
            {
                ImVec4 status_color = is_running ? ImVec4(0.2f, 0.8f, 0.2f, 1.0f) : ImVec4(0.8f, 0.3f, 0.3f, 1.0f);
                ImGui::PushStyleColor(ImGuiCol_Text, status_color);
                ImGui::Text("[%s]", is_running ? "RUNNING" : "STOPPED");
                ImGui::PopStyleColor();
                ImGui::SameLine();
                ImGui::Text("Stage: %d  |  Pos: %.3f  Vel: %.3f  Acc: %.3f",
                    profiler.stage, profiler.CurrentPosition, profiler.CurrentVelocity, profiler.CurrentAcceleration);
            }
            ImGui::Separator();

            // --- Control Buttons ---
            {
                float btn_w = (ImGui::GetContentRegionAvail().x - ImGui::GetStyle().ItemSpacing.x * 3) / 4.0f;
                ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.2f, 0.6f, 0.2f, 1.0f));
                if (ImGui::Button("START", ImVec2(btn_w, 32)))
                    startMotion();
                ImGui::PopStyleColor();

                ImGui::SameLine();
                ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.7f, 0.2f, 0.2f, 1.0f));
                if (ImGui::Button("STOP", ImVec2(btn_w, 32)))
                {
                    rnd_thread_active = false;
                    stopMotion();
                }
                ImGui::PopStyleColor();

                ImGui::SameLine();
                ImGui::PushStyleColor(ImGuiCol_Button, rnd_thread_active.load() ? ImVec4(0.8f, 0.5f, 0.1f, 1.0f) : ImVec4(0.3f, 0.4f, 0.7f, 1.0f));
                if (ImGui::Button(rnd_thread_active.load() ? "STOP RND" : "RANDOMIZE", ImVec2(btn_w, 32)))
                {
                    if (!rnd_thread_active.load())
                    {
                        is_running = true;
                        rnd_thread_active = true;
                        rnd_thread = std::thread([&]()
                        {
                            while (rnd_thread_active.load())
                                randomizeParameters();
                        });
                        rnd_thread.detach();
                    }
                    else
                    {
                        rnd_thread_active = false;
                    }
                }
                ImGui::PopStyleColor();

                ImGui::SameLine();
                if (ImGui::Button("RESET", ImVec2(btn_w, 32)))
                    resetData();
            }
            ImGui::Spacing();

            // --- Motion Parameters ---
            if (ImGui::CollapsingHeader("Motion Parameters", ImGuiTreeNodeFlags_DefaultOpen))
            {
                ImGui::PushItemWidth(-1);
                ImGui::InputDouble("Target Position", &profiler.TargetPosition, 0.1, 1.0, "%.3f");
                ImGui::InputDouble("Max Velocity", &profiler.MaxVelocity, 0.1, 1.0, "%.3f");
                ImGui::InputDouble("Max Acceleration", &profiler.MaxAcceleration, 1.0, 10.0, "%.3f");
                ImGui::InputDouble("Max Deceleration", &profiler.MaxDeceleration, 1.0, 10.0, "%.3f");
                ImGui::InputDouble("Jerk", &profiler.Jerk, 10.0, 100.0, "%.3f");
                ImGui::PopItemWidth();
            }

            // --- Randomization Settings ---
            if (ImGui::CollapsingHeader("Randomization Settings"))
            {
                ImGui::Text("Constraints: vel <= min(acc,decc) <= jerk");
                ImGui::Spacing();

                ImGui::PushItemWidth(120);
                ImGui::Text("Position Range:");
                ImGui::InputDouble("Pos Min", &rnd_pos_min, 0.1, 1.0, "%.1f");
                ImGui::SameLine();
                ImGui::InputDouble("Pos Max", &rnd_pos_max, 0.1, 1.0, "%.1f");

                ImGui::Text("Jerk Range:");
                ImGui::InputDouble("Jerk Min", &rnd_jerk_min, 10.0, 100.0, "%.0f");
                ImGui::SameLine();
                ImGui::InputDouble("Jerk Max", &rnd_jerk_max, 10.0, 100.0, "%.0f");

                ImGui::Text("Acceleration Min:");
                ImGui::InputDouble("Acc Min", &rnd_acc_min, 1.0, 10.0, "%.0f");

                ImGui::Text("Deceleration Min:");
                ImGui::InputDouble("Decc Min", &rnd_decc_min, 1.0, 10.0, "%.0f");

                ImGui::Text("Velocity Min:");
                ImGui::InputDouble("Vel Min", &rnd_vel_min, 0.1, 1.0, "%.1f");

                ImGui::Text("Delay Between Motions (ms):");
                ImGui::InputInt("Delay Min", &rnd_delay_min, 100, 500);
                ImGui::SameLine();
                ImGui::InputInt("Delay Max", &rnd_delay_max, 100, 500);
                ImGui::PopItemWidth();
            }

            // --- Profile Details ---
            if (ImGui::CollapsingHeader("Profile Details"))
            {
                if (ImGui::BeginTable("profile_table", 4, ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg | ImGuiTableFlags_SizingFixedFit))
                {
                    ImGui::TableSetupColumn("Phase");
                    ImGui::TableSetupColumn("Time");
                    ImGui::TableSetupColumn("Distance");
                    ImGui::TableSetupColumn("Vel / Acc");
                    ImGui::TableHeadersRow();

                    auto row = [](const char* label, double t, double x, double v, double a) {
                        ImGui::TableNextRow();
                        ImGui::TableNextColumn(); ImGui::Text("%s", label);
                        ImGui::TableNextColumn(); ImGui::Text("%.4f", t);
                        ImGui::TableNextColumn(); ImGui::Text("%.4f", x);
                        ImGui::TableNextColumn(); ImGui::Text("v=%.3f a=%.3f", v, a);
                    };

                    row("Jerk+",   profiler.t11, profiler.x11, profiler.v11, profiler.a11);
                    row("Const A", profiler.t12, profiler.x12, profiler.v12, profiler.a12);
                    row("Jerk-",   profiler.t13, profiler.x13, profiler.v13, profiler.a13);
                    row("Jerk-",   profiler.t21, profiler.x21, profiler.v21, profiler.a21);
                    row("Const D", profiler.t22, profiler.x22, profiler.v22, profiler.a22);
                    row("Jerk+",   profiler.t23, profiler.x23, profiler.v23, profiler.a23);

                    ImGui::EndTable();
                }
                ImGui::Text("Total Distance: %.4f", profiler.x11 + profiler.x12 + profiler.x13 + profiler.x21 + profiler.x22 + profiler.x23);
            }

            ImGui::End();
        }

        // Plot window - right side (YENİ YAPIDAKİ MODERN GRAFİKLER)
        ImGui::SetNextWindowPos(ImVec2(400, 0));
        ImGui::SetNextWindowSize(ImVec2(WINDOW_WIDTH - 400, WINDOW_HEIGHT));
        if (ImGui::Begin("Motion Plots", nullptr,
                         ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoMove |
                             ImGuiWindowFlags_NoCollapse))
        {

            // Calculate time window for X-axis (show last 10 seconds or all data)
            float time_min = 0.0f;
            float time_max = current_time;
            if (current_time > 10.0f)
            {
                time_min = current_time - 10.0f; // Show last 10 seconds
            }

            // Position plot
            if (ImPlot::BeginPlot("Position", ImVec2(-1, 250)))
            {
                ImPlot::SetupAxes("Time (s)", "Position");
                ImPlot::SetupAxisLimits(ImAxis_X1, time_min, time_max, ImGuiCond_Always);
                ImPlot::SetupAxisLimits(ImAxis_Y1, pos_min, pos_max, ImGuiCond_Once);
                ImPlot::SetupAxis(ImAxis_Y1, nullptr, ImPlotAxisFlags_AutoFit);
                if (!time_data.empty() && !position_data.empty())
                {
                    ImPlot::PlotLine("", time_data.data(), position_data.data(), time_data.size());
                }
                drawReferenceLine(profiler.TargetPosition, ImVec4(1, 0, 0, 0.5f));
                ImPlot::EndPlot();
            }

            // Velocity plot
            if (ImPlot::BeginPlot("Velocity", ImVec2(-1, 250)))
            {
                ImPlot::SetupAxes("Time (s)", "Velocity");
                ImPlot::SetupAxisLimits(ImAxis_X1, time_min, time_max, ImGuiCond_Always);
                ImPlot::SetupAxisLimits(ImAxis_Y1, vel_min, vel_max, ImGuiCond_Once);
                ImPlot::SetupAxis(ImAxis_Y1, nullptr, ImPlotAxisFlags_AutoFit);
                if (!time_data.empty() && !velocity_data.empty())
                {
                    ImPlot::PlotLine("", time_data.data(), velocity_data.data(), time_data.size());
                }
                drawReferenceLine(profiler.MaxVelocity, ImVec4(1, 0, 0, 0.5f));
                ImPlot::EndPlot();
            }

            // Acceleration plot
            if (ImPlot::BeginPlot("Acceleration", ImVec2(-1, 250)))
            {
                ImPlot::SetupAxes("Time (s)", "Acceleration");
                ImPlot::SetupAxisLimits(ImAxis_X1, time_min, time_max, ImGuiCond_Always);
                ImPlot::SetupAxisLimits(ImAxis_Y1, acc_min, acc_max, ImGuiCond_Once);
                ImPlot::SetupAxis(ImAxis_Y1, nullptr, ImPlotAxisFlags_AutoFit);
                if (!time_data.empty() && !acceleration_data.empty())
                {
                    ImPlot::PlotLine("", time_data.data(), acceleration_data.data(), time_data.size());
                }
                drawReferenceLine(profiler.MaxAcceleration, ImVec4(1, 0, 0, 0.5f));
                drawReferenceLine(-profiler.MaxDeceleration, ImVec4(0, 1, 0, 0.5f));
                ImPlot::EndPlot();
            }

            ImGui::End();
        }

        // Rendering
        ImGui::Render();
        int display_w, display_h;
        glfwGetFramebufferSize(window, &display_w, &display_h);
        glViewport(0, 0, display_w, display_h);
        glClearColor(0.1f, 0.1f, 0.1f, 1.0f);
        glClear(GL_COLOR_BUFFER_BIT);
        ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());

        glfwSwapBuffers(window);
    }

    // Cleanup
    ImGui_ImplOpenGL3_Shutdown();
    ImGui_ImplGlfw_Shutdown();
    ImPlot::DestroyContext();
    ImGui::DestroyContext();

    glfwDestroyWindow(window);
    glfwTerminate();

    return 0;
}