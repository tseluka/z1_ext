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
            objectName: "dofName_" + row.dof
            text: { Language.code; return Studio.dofName(row.dof) }
            color: row.selected ? "#9cc3ff" : "#d6dae2"
            font.bold: row.selected
            Layout.preferredWidth: Language.code === "ka" ? 80 : 54
        }
        RelativeSlider {
            id: slider
            objectName: "dofSlider_" + row.dof
            Layout.fillWidth: true
            from: Studio.dofMin(row.dof)
            to: Studio.dofMax(row.dof)
            enabled: row.enabledForInput
            value: { Studio.revision; return Studio.dofActual(row.dof) }
            onPressStarted: row.picked()
            onDragTo: (v) => Studio.dragDofTo(row.dof, v)
            onReleased: Studio.stopDof(row.dof)
        }
        Label {
            Layout.preferredWidth: 62
            horizontalAlignment: Text.AlignRight
            color: "#d6dae2"
            font.family: "monospace"
            text: { Studio.revision; return (Studio.dofActual(row.dof) * row.scaleOut).toFixed(1) + (row.prismatic ? " mm" : "°") }
        }
        ToolButton {
            objectName: "dofReset_" + row.dof
            text: "↺"
            implicitWidth: 26
            implicitHeight: 26
            enabled: { Studio.revision; return row.enabledForInput && Math.abs(Studio.dofTarget(row.dof)) > 1e-4 }
            ToolTip.visible: hovered
            ToolTip.delay: 500
            ToolTip.text: qsTr("Reset to 0")
            onClicked: {
                row.picked()
                Studio.resetDof(row.dof)
            }
        }
    }
    TapHandler { onTapped: row.picked() }
}
