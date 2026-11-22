// One degree of freedom: name, slider (sets the target), commanded value.
import QtQuick
import QtQuick.Controls
import QtQuick.Layouts
import Z1Studio.Core

Rectangle {
    id: row
    required property int dof
    property bool selected: false
    property bool hovered: false
    property bool enabledForInput: true
    signal picked()

    readonly property bool prismatic: Studio.dofPrismatic(dof)
    readonly property real scaleOut: prismatic ? 1000 : 180 / Math.PI   // mm or degrees

    implicitHeight: 34
    radius: 4
    color: selected ? "#26344a" : hovered ? "#222a36" : "transparent"
    border.color: selected ? "#3d7bd9" : "transparent"

    RowLayout {
        anchors.fill: parent
        anchors.leftMargin: 8
        anchors.rightMargin: 8
        spacing: 8
        Label {
            text: Studio.dofName(row.dof)
            color: row.selected ? "#9cc3ff" : "#d6dae2"
            font.bold: row.selected
            Layout.preferredWidth: 54
        }
        Slider {
            id: slider
            Layout.fillWidth: true
            from: Studio.dofMin(row.dof)
            to: Studio.dofMax(row.dof)
            enabled: row.enabledForInput
            stepSize: 0
            value: { Studio.revision; return pressed ? value : Studio.dofValue(row.dof) }
            onMoved: Studio.dragDofTo(row.dof, value)
            onPressedChanged: {
                if (pressed)
                    row.picked()
                else
                    Studio.stopDof(row.dof)
            }
        }
        Label {
            Layout.preferredWidth: 62
            horizontalAlignment: Text.AlignRight
            color: "#d6dae2"
            font.family: "monospace"
            text: { Studio.revision; return (Studio.dofValue(row.dof) * row.scaleOut).toFixed(1) + (row.prismatic ? " mm" : "°") }
        }
    }
    TapHandler { onTapped: row.picked() }
}
