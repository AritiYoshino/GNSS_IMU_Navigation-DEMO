#define WIN32_LEAN_AND_MEAN
#include <windows.h>

#include <atomic>
#include <filesystem>
#include <string>
#include <thread>

namespace {

constexpr int ID_IMU = 1001;
constexpr int ID_MODE = 1002;
constexpr int ID_OUT = 1003;
constexpr int ID_RUN = 1004;
constexpr int ID_LOG = 1005;
constexpr int ID_STATUS = 1006;
constexpr UINT WM_APP_LOG = WM_APP + 1;
constexpr UINT WM_APP_DONE = WM_APP + 2;

HWND g_imu = nullptr;
HWND g_mode = nullptr;
HWND g_out = nullptr;
HWND g_run = nullptr;
HWND g_log = nullptr;
HWND g_status = nullptr;
std::atomic<bool> g_running{false};

std::filesystem::path executable_dir() {
  char buffer[MAX_PATH]{};
  const DWORD length = GetModuleFileNameA(nullptr, buffer, MAX_PATH);
  return std::filesystem::path(std::string(buffer, length)).parent_path();
}

void set_text(HWND h, const std::string& value) {
  SetWindowTextA(h, value.c_str());
}

std::string get_text(HWND h) {
  const int n = GetWindowTextLengthA(h);
  std::string value(static_cast<size_t>(n) + 1, '\0');
  GetWindowTextA(h, value.data(), n + 1);
  value.resize(static_cast<size_t>(n));
  return value;
}

void append_log(const std::string& line) {
  const int n = GetWindowTextLengthA(g_log);
  SendMessageA(g_log, EM_SETSEL, n, n);
  SendMessageA(g_log, EM_REPLACESEL, FALSE,
               reinterpret_cast<LPARAM>(line.c_str()));
}

void post_log(const std::string& line) {
  auto* copy = new std::string(line);
  PostMessageA(GetParent(g_log), WM_APP_LOG, 0,
               reinterpret_cast<LPARAM>(copy));
}

void run_experiment() {
  if (g_running.exchange(true)) return;
  EnableWindow(g_run, FALSE);
  set_text(g_status, "Running...");
  set_text(g_log, "");

  const std::string imu = get_text(g_imu);
  const std::string mode = get_text(g_mode);
  const std::string out = get_text(g_out);
  std::thread([imu, mode, out]() {
    SECURITY_ATTRIBUTES sa{sizeof(SECURITY_ATTRIBUTES), nullptr, TRUE};
    HANDLE read_pipe = nullptr;
    HANDLE write_pipe = nullptr;
    if (!CreatePipe(&read_pipe, &write_pipe, &sa, 0)) {
      post_log("Cannot create output pipe.\r\n");
      PostMessageA(GetParent(g_log), WM_APP_DONE, 1, 0);
      g_running = false;
      return;
    }
    SetHandleInformation(read_pipe, HANDLE_FLAG_INHERIT, 0);

    const auto bin_dir = executable_dir();
    const auto project_dir = bin_dir.parent_path();
    const auto navsim_path = bin_dir / "navsim.exe";
    std::string command = "\"" + navsim_path.string() + "\" --config \"" +
                          (project_dir / "config" / "imus.json").string() +
                          "\" --imu " + imu + " --mode " + mode + " --out \"" +
                          (project_dir / out).string() + "\"";
    STARTUPINFOA si{};
    si.cb = sizeof(si);
    si.dwFlags = STARTF_USESTDHANDLES;
    si.hStdOutput = write_pipe;
    si.hStdError = write_pipe;
    PROCESS_INFORMATION pi{};
    std::string mutable_command = command;
    const BOOL started = CreateProcessA(nullptr, mutable_command.data(),
                                        nullptr, nullptr, TRUE, CREATE_NO_WINDOW,
                                        nullptr, project_dir.string().c_str(), &si,
                                        &pi);
    CloseHandle(write_pipe);
    if (!started) {
      post_log("Cannot start navsim.exe. Build the project first and keep both\r\n"
               "executables in the same build directory.\r\n");
      CloseHandle(read_pipe);
      PostMessageA(GetParent(g_log), WM_APP_DONE, 1, 0);
      g_running = false;
      return;
    }

    char buffer[2048];
    DWORD bytes = 0;
    while (ReadFile(read_pipe, buffer, sizeof(buffer) - 1, &bytes, nullptr) &&
           bytes > 0) {
      buffer[bytes] = '\0';
      post_log(buffer);
    }
    WaitForSingleObject(pi.hProcess, INFINITE);
    DWORD exit_code = 1;
    GetExitCodeProcess(pi.hProcess, &exit_code);
    CloseHandle(pi.hThread);
    CloseHandle(pi.hProcess);
    CloseHandle(read_pipe);
    PostMessageA(GetParent(g_log), WM_APP_DONE, exit_code == 0 ? 0 : 1, 0);
    g_running = false;
  }).detach();
}

HWND make_control(const char* class_name, const char* text, DWORD style,
                  HWND parent, int id, int x, int y, int w, int h) {
  return CreateWindowExA(WS_EX_CLIENTEDGE, class_name, text, style,
                         x, y, w, h, parent, reinterpret_cast<HMENU>(id),
                         GetModuleHandleA(nullptr), nullptr);
}

void layout(HWND hwnd) {
  RECT r{};
  GetClientRect(hwnd, &r);
  const int margin = 18;
  const int panel_width = 245;
  MoveWindow(g_imu, margin, 54, panel_width - 2 * margin, 28, TRUE);
  MoveWindow(g_mode, margin, 116, panel_width - 2 * margin, 28, TRUE);
  MoveWindow(g_out, margin, 178, panel_width - 2 * margin, 28, TRUE);
  MoveWindow(g_run, margin, 226, panel_width - 2 * margin, 34, TRUE);
  MoveWindow(g_log, panel_width, 32, r.right - panel_width - margin, r.bottom - 82,
             TRUE);
  MoveWindow(g_status, panel_width, r.bottom - 42, r.right - panel_width - margin,
             24, TRUE);
}

LRESULT CALLBACK window_proc(HWND hwnd, UINT msg, WPARAM wp, LPARAM lp) {
  switch (msg) {
    case WM_CREATE: {
      CreateWindowExA(0, "STATIC", "IMU", WS_CHILD | WS_VISIBLE,
                      18, 31, 200, 20, hwnd, nullptr, nullptr, nullptr);
      CreateWindowExA(0, "STATIC", "Mode", WS_CHILD | WS_VISIBLE,
                      18, 93, 200, 20, hwnd, nullptr, nullptr, nullptr);
      CreateWindowExA(0, "STATIC", "Output directory", WS_CHILD | WS_VISIBLE,
                      18, 155, 200, 20, hwnd, nullptr, nullptr, nullptr);
      g_imu = make_control("COMBOBOX", "all", WS_CHILD | WS_VISIBLE | CBS_DROPDOWNLIST,
                           hwnd, ID_IMU, 18, 54, 209, 28);
      for (const char* name : {"all", "ICM20602", "ADIS16460", "ADIS16465", "i300"})
        SendMessageA(g_imu, CB_ADDSTRING, 0, reinterpret_cast<LPARAM>(name));
      SendMessageA(g_imu, CB_SETCURSEL, 0, 0);
      g_mode = make_control("COMBOBOX", "both", WS_CHILD | WS_VISIBLE | CBS_DROPDOWNLIST,
                            hwnd, ID_MODE, 18, 116, 209, 28);
      for (const char* mode : {"both", "ins", "ekf"})
        SendMessageA(g_mode, CB_ADDSTRING, 0, reinterpret_cast<LPARAM>(mode));
      SendMessageA(g_mode, CB_SETCURSEL, 0, 0);
      g_out = make_control("EDIT", "results", WS_CHILD | WS_VISIBLE | ES_AUTOHSCROLL,
                           hwnd, ID_OUT, 18, 178, 209, 28);
      g_run = make_control("BUTTON", "Run experiment", WS_CHILD | WS_VISIBLE | BS_PUSHBUTTON,
                           hwnd, ID_RUN, 18, 226, 209, 34);
      g_log = make_control("EDIT", "", WS_CHILD | WS_VISIBLE | ES_MULTILINE |
                           ES_AUTOVSCROLL | ES_READONLY | WS_VSCROLL,
                           hwnd, ID_LOG, 245, 32, 500, 400);
      g_status = make_control("STATIC", "Ready", WS_CHILD | WS_VISIBLE,
                              hwnd, ID_STATUS, 245, 450, 500, 24);
      layout(hwnd);
      return 0;
    }
    case WM_SIZE:
      layout(hwnd);
      return 0;
    case WM_COMMAND:
      if (LOWORD(wp) == ID_RUN && HIWORD(wp) == BN_CLICKED) run_experiment();
      return 0;
    case WM_APP_LOG: {
      auto* line = reinterpret_cast<std::string*>(lp);
      append_log(*line);
      delete line;
      return 0;
    }
    case WM_APP_DONE:
      EnableWindow(g_run, TRUE);
      set_text(g_status, wp == 0 ? "Completed. Results written to output directory."
                                 : "Failed. See log for details.");
      return 0;
    case WM_DESTROY:
      PostQuitMessage(0);
      return 0;
  }
  return DefWindowProcA(hwnd, msg, wp, lp);
}

}  // namespace

int WINAPI WinMain(HINSTANCE instance, HINSTANCE, LPSTR, int show) {
  const char* class_name = "NavDeskWindow";
  WNDCLASSA wc{};
  wc.hInstance = instance;
  wc.lpfnWndProc = window_proc;
  wc.lpszClassName = class_name;
  wc.hCursor = LoadCursor(nullptr, IDC_ARROW);
  wc.hbrBackground = reinterpret_cast<HBRUSH>(COLOR_WINDOW + 1);
  RegisterClassA(&wc);
  HWND hwnd = CreateWindowExA(0, class_name, "Navigation Desktop",
                              WS_OVERLAPPEDWINDOW, CW_USEDEFAULT, CW_USEDEFAULT,
                              980, 640, nullptr, nullptr, instance, nullptr);
  ShowWindow(hwnd, show);
  UpdateWindow(hwnd);
  MSG msg{};
  while (GetMessageA(&msg, nullptr, 0, 0) > 0) {
    TranslateMessage(&msg);
    DispatchMessageA(&msg);
  }
  return static_cast<int>(msg.wParam);
}
