#pragma once
#include "imgui.h"

namespace traffic::ui
{
    inline bool primaryButton(const char *label, ImVec2 size = ImVec2(0, 0))
    {
        ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(.12f, .48f, .43f, 1));
        ImGui::PushStyleColor(ImGuiCol_ButtonHovered, ImVec4(.16f, .59f, .52f, 1));
        ImGui::PushStyleColor(ImGuiCol_ButtonActive, ImVec4(.10f, .39f, .35f, 1));
        const bool clicked = ImGui::Button(label, size);
        ImGui::PopStyleColor(3);
        return clicked;
    }

    inline void help(const char *description)
    {
        ImGui::SameLine();
        ImGui::TextDisabled("(?)");
        if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled))
        {
            ImGui::BeginTooltip();
            ImGui::PushTextWrapPos(ImGui::GetFontSize() * 26);
            ImGui::TextUnformatted(description);
            ImGui::PopTextWrapPos();
            ImGui::EndTooltip();
        }
    }

    // Call inside a table cell so cards follow the available workspace width.
    inline void metric(const char *label, const char *value)
    {
        ImGui::PushID(label);
        ImGui::BeginChild("Metric", ImVec2(0, 78), ImGuiChildFlags_Borders);
        ImGui::TextDisabled("%s", label);
        ImGui::PushFont(ImGui::GetFont(), ImGui::GetFontSize() * 1.3f);
        ImGui::TextUnformatted(value);
        ImGui::PopFont();
        ImGui::EndChild();
        ImGui::PopID();
    }
}
