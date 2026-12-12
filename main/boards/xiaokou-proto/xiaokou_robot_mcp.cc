// M3-B: device-side `self.robot.*` MCP tools for the xiaokou-proto board.
//
// Tools registered in the board constructor (the only supported window): after the head
// subsystem starts and before Application::Initialize() adds the common tools, so the
// inventory log counts them and `tools/list` exposes them to the cloud LLM.
//
// Threading: callbacks run on the application main task. Every handler is non-blocking:
// head moves are single bus transactions, gestures enqueue an action for the 20 Hz head
// task, and expression changes post an atomic request to the peripheral task.
#include "xiaokou_robot_mcp.h"

#include <cstdio>
#include <cstring>
#include <string>

#include <esp_console.h>
#include <esp_log.h>
#include <esp_timer.h>

#include "mcp_server.h"
#include "xiaokou_apps.h"
#include "xiaokou_brain.h"
#include "xiaokou_core/events/event_bus.h"
#include "xiaokou_core/face/face_types.h"
#include "xiaokou_core/motion/action.h"
#include "xiaokou_hal_esp/head_subsystem.h"
#include "xiaokou_hal_esp/servo_subsystem.h"
#include "xiaokou_peripherals.h"

namespace {

constexpr char kTag[] = "XiaokouMcp";

using xk::face::Expression;
using xk::hal::esp::HeadStatus;
using xk::hal::esp::HeadSubsystem;
using xk::motion::ActionId;

HeadSubsystem& Head() { return HeadSubsystem::Instance(); }

bool StartRobotAction(ActionId id) {
    if (!Head().started() || xk::motion::action_def(id) == nullptr) {
        return false;
    }
    Head().MarkManualOverride(4000);
    xk::hal::esp::ServoSubsystem::Instance().MarkManualOverride(4000);
    return Head().StartAction(id);
}

const char* DirectionPanTilt(const std::string& direction, float& pan, float& tilt) {
    if (direction == "left") {
        pan = 112.0f;
        tilt = 150.0f;
        return "left";
    }
    if (direction == "right") {
        pan = 188.0f;
        tilt = 150.0f;
        return "right";
    }
    if (direction == "up") {
        pan = 150.0f;
        tilt = 176.0f;
        return "up";
    }
    if (direction == "down") {
        pan = 150.0f;
        tilt = 124.0f;
        return "down";
    }
    pan = 150.0f;
    tilt = 150.0f;
    return "center";
}

std::string HeadStatusText() {
    const HeadStatus status = Head().Status();
    char face[16] = {"neutral"};
    XiaokouGetFaceExpression(face, sizeof(face));
    char brain_summary[192] = {};
    XiaokouBrainGetSummary(brain_summary, sizeof(brain_summary));
    XiaokouSensorSummary sensors{};
    XiaokouGetSensorSummary(sensors);
    char buffer[640] = {};
    std::snprintf(buffer, sizeof(buffer),
                  "head_online=%d pan=%.1f tilt=%.1f target=(%.1f,%.1f) action=%s "
                  "running=%d expression=%s guard=%s torque=%s | %s | "
                  "presence=%d dist=%.2fm temp=%.1fC rh=%.0f%% lux=%.0f app=%s",
                  (status.pan_online && status.tilt_online) ? 1 : 0, status.pan_deg,
                  status.tilt_deg, status.pan_target_deg, status.tilt_target_deg,
                  xk::motion::action_id(status.action), status.action_running ? 1 : 0, face,
                  status.protecting ? "protecting" : "idle",
                  status.torque_enabled ? "enabled" : "free", brain_summary,
                  sensors.radar_present ? 1 : 0, sensors.radar_distance_m, sensors.temp_c,
                  sensors.rh_pct, sensors.lux, XiaokouAppsActiveId());
    return std::string(buffer);
}

int McpCommand(void* /*context*/, int argc, char** argv) {
    auto& mcp = McpServer::GetInstance();
    std::string request;
    if (argc >= 2 && std::strcmp(argv[1], "list") == 0) {
        request = R"({"jsonrpc":"2.0","id":1,"method":"tools/list","params":{}})";
        std::puts("[mcp] tools/list");
    } else if (argc >= 3 && std::strcmp(argv[1], "call") == 0) {
        const char* arguments = argc >= 4 ? argv[3] : "{}";
        request = std::string(R"({"jsonrpc":"2.0","id":1,"method":"tools/call","params":)"
                              R"({"name":")") +
                  argv[2] + R"(","arguments":)" + arguments + "}}";
        std::printf("[mcp] tools/call %s\n", argv[2]);
    } else {
        std::puts("usage: mcp list | mcp call <tool-name> [json-arguments]");
        return 1;
    }
    std::fflush(stdout);
    // tools/list is answered synchronously on this task; tools/call results are delivered
    // asynchronously on the application main task through the captureless sender below.
    mcp.ParseMessage(request, [](const std::string& payload) {
        std::printf("[mcp] reply %s\n", payload.c_str());
        std::fflush(stdout);
    });
    return 0;
}

}  // namespace

void RegisterXiaokouRobotTools() {
    auto& mcp = McpServer::GetInstance();

    mcp.AddTool("self.robot.look",
                "Turn the head to look at the user. direction: left|right|up|down|center. "
                "Optional pan_deg/tilt_deg override the direction when non-zero "
                "(pan 80..220, tilt 105..195, 150 is straight ahead). "
                "中文：转头看用户/向左看/向右看/抬头/低头/看向中间。",
                PropertyList({Property("direction", kPropertyTypeString, std::string("center")),
                              Property("pan_deg", kPropertyTypeInteger, 0, -1, 360),
                              Property("tilt_deg", kPropertyTypeInteger, 0, -1, 360)}),
                [](const PropertyList& properties) -> ToolResult {
                    const std::string direction = properties["direction"].value<std::string>();
                    float pan = 150.0f;
                    float tilt = 150.0f;
                    const char* label = DirectionPanTilt(direction, pan, tilt);
                    const int pan_override = properties["pan_deg"].value<int>();
                    const int tilt_override = properties["tilt_deg"].value<int>();
                    if (pan_override != 0) {
                        pan = static_cast<float>(pan_override);
                    }
                    if (tilt_override != 0) {
                        tilt = static_cast<float>(tilt_override);
                    }
                    const HeadStatus status = Head().Status();
                    if (!status.bus_ready) {
                        return std::unexpected("head servo bus not ready");
                    }
                    Head().MarkManualOverride(4000);
                    Head().MovePose(pan, tilt, 500);
                    ESP_LOGI(kTag, "tool look direction=%s pan=%.1f tilt=%.1f", label, pan, tilt);
                    char reply[96] = {};
                    std::snprintf(reply, sizeof(reply), "looking %s (pan=%.1f, tilt=%.1f)", label,
                                  pan, tilt);
                    return std::string(reply);
                });

    const auto gesture_tool = [&mcp](const char* name, const char* description, ActionId id,
                                     const char* reply) {
        mcp.AddTool(name, description, PropertyList(),
                    [name, id, reply](const PropertyList&) -> ToolResult {
                        if (!StartRobotAction(id)) {
                            return std::unexpected(std::string("failed to start action ") +
                                                   xk::motion::action_id(id));
                        }
                        ESP_LOGI(kTag, "tool %s action=%s queued", name, xk::motion::action_id(id));
                        return std::string(reply);
                    });
    };
    gesture_tool("self.robot.nod", "Nod the head up and down as agreement. 中文：点头/同意/是的.",
                 ActionId::Nod, "nodding");
    gesture_tool("self.robot.shake_head",
                 "Shake the head left and right as disagreement. 中文：摇头/不同意/不是.",
                 ActionId::Shake, "shaking head");
    gesture_tool("self.robot.wave",
                 "Raise and swing one arm to wave hello/goodbye, with a happy face. "
                 "中文：挥手/挥挥手/打招呼/再见/摆手.",
                 ActionId::Wave, "waving");
    gesture_tool("self.robot.stretch",
                 "Stretch both arms and the head like waking up. 中文：伸懒腰/起床/舒展.",
                 ActionId::Stretch, "stretching");
    gesture_tool("self.robot.home",
                 "Return the head and both arms to the neutral pose. "
                 "中文：回正/恢复原位/回到中间.",
                 ActionId::Home, "back to neutral");

    mcp.AddTool("self.robot.set_emotion",
                "Change the vector-face expression. emotion: neutral|happy|sad|angry|"
                "surprised|sleepy|dizzy|love|thinking|listening|speaking|confused "
                "(use angry for a funny grumpy face, surprised/confused for a funny face). "
                "中文：表情/做个鬼脸（用 angry 或 surprised/confused）/笑/生气/难过/惊讶.",
                PropertyList({Property("emotion", kPropertyTypeString, std::string("neutral"))}),
                [](const PropertyList& properties) -> ToolResult {
                    const std::string emotion = properties["emotion"].value<std::string>();
                    Expression expression{};
                    if (!xk::face::expression_from_id(emotion, expression)) {
                        return std::unexpected("unknown emotion: " + emotion);
                    }
                    XiaokouSetManualFaceExpression(xk::face::expression_id(expression), 4000);
                    const uint32_t now_ms = static_cast<uint32_t>(esp_timer_get_time() / 1000);
                    XiaokouEventBus().publish(xk::Event::llm_emotion(expression, 1.0f, now_ms));
                    ESP_LOGI(kTag, "tool set_emotion=%s", xk::face::expression_id(expression));
                    return std::string("expression set to ") + xk::face::expression_id(expression);
                });

    mcp.AddTool("self.robot.sleep",
                "Put XiaoKou into sleeping / nap state (droop head, dim lights, sleepy face). "
                "中文：睡觉/打盹/休息/晚安.",
                PropertyList(), [](const PropertyList&) -> ToolResult {
                    const uint32_t now_ms = static_cast<uint32_t>(esp_timer_get_time() / 1000);
                    XiaokouEventBus().publish(xk::Event::brain_command(
                        xk::BrainCommandKind::Sleep, Expression::Sleepy, "", now_ms));
                    return std::string("going to sleep");
                });

    mcp.AddTool("self.robot.wake",
                "Wake XiaoKou up from sleeping state and return to alert idle pose. "
                "中文：醒醒/起床/唤醒.",
                PropertyList(), [](const PropertyList&) -> ToolResult {
                    const uint32_t now_ms = static_cast<uint32_t>(esp_timer_get_time() / 1000);
                    XiaokouEventBus().publish(xk::Event::brain_command(
                        xk::BrainCommandKind::Wake, Expression::Neutral, "", now_ms));
                    return std::string("waking up");
                });

    mcp.AddTool("self.robot.get_status",
                "Read the robot head/arm motion, 5D mood, sensor readings and current expression. "
                "中文：查询头部/手臂/情绪/温湿度和人感状态.",
                PropertyList(), [](const PropertyList&) -> ToolResult { return HeadStatusText(); });

    esp_console_cmd_t command = {};
    command.command = "mcp";
    command.help = "Local MCP diagnostics: mcp list | mcp call <tool> [json]";
    command.hint = "list | call <tool-name> [json-arguments]";
    command.func_w_context = &McpCommand;
    const esp_err_t console_err = esp_console_cmd_register(&command);
    if (console_err != ESP_OK) {
        ESP_LOGW(kTag, "mcp console command unavailable: %s", esp_err_to_name(console_err));
    }

    ESP_LOGI(kTag,
             "registered 10 self.robot.* MCP tools: look,nod,shake_head,wave,stretch,home,"
             "set_emotion,sleep,wake,get_status");
}
