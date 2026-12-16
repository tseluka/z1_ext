// Right-hand panel: mode, live link, joints, recording, saved takes.
import QtQuick
import QtQuick.Controls
import QtQuick.Layouts
import QtQuick.Dialogs
import QtCore
import Z1Studio.Core

Rectangle {
    id: panel
    color: "#16181d"
    property int selectedDof: 1
    property int hoverDof: -1
    signal dofPicked(int dof)
    signal saveRequested()

    Settings {
        id: settings
        property bool externalController: false
        property string host: "127.0.0.1"
    }

    component Section: Label {
        color: "#8a93a3"
        font.pixelSize: 11
        font.bold: true
        font.capitalization: Language.code === "ka" ? Font.MixedCase : Font.AllUppercase
        Layout.topMargin: 10
    }

    ScrollView {
        anchors.fill: parent
        contentWidth: availableWidth
        clip: true

        ColumnLayout {
            width: parent.width
            spacing: 6

            // ------------------------------------------------ header
            ColumnLayout {
                Layout.margins: 14
                Layout.bottomMargin: 0
                spacing: 8
                Label { text: "Z1 Studio"; font.pixelSize: 20; font.bold: true; color: "white" }
            }

            // ------------------------------------------------ arm connection (connected = driving the arm)
            ColumnLayout {
                Layout.leftMargin: 14
                Layout.rightMargin: 14
                Layout.fillWidth: true
                spacing: 6
                RowLayout {
                    TextField {
                        id: hostField
                        Layout.fillWidth: true
                        text: settings.host
                        enabled: !Studio.linkOpen && !Studio.linkStopping
                        placeholderText: qsTr("controller IP")
                    }
                    Button {
                        enabled: !Studio.linkStopping
                        text: Studio.linkOpen ? qsTr("Disconnect") : qsTr("Connect")
                        onClicked: {
                            if (Studio.linkOpen) {
                                Studio.disconnectLink()
                            } else if (Studio.connectLink(hostField.text, !external.checked)) {
                                settings.host = hostField.text
                            }
                        }
                    }
                }
                CheckBox {
                    id: external
                    visible: Qt.platform.os === "linux" && hostField.text.trim() === "127.0.0.1"
                    enabled: !Studio.linkOpen && !Studio.linkStopping
                    text: qsTr("Use external controller")
                    checked: settings.externalController
                    onToggled: settings.externalController = checked
                    palette.windowText: "#d6dae2"
                }
                RowLayout {
                    Rectangle {
                        width: 10; height: 10; radius: 5
                        color: !Studio.linkOpen ? "#555" : !Studio.linkAlive ? "#d9a53d"
                             : Studio.controlling ? "#4caf50" : "#3d7bd9"
                    }
                    Label { objectName: "linkStatus"; text: Studio.linkStatus; color: "#d6dae2"; Layout.fillWidth: true; wrapMode: Text.Wrap }
                }
            }

            // ------------------------------------------------ gamepad
            ColumnLayout {
                Layout.leftMargin: 14
                Layout.rightMargin: 14
                Layout.fillWidth: true
                spacing: 6
                Section { text: qsTr("Gamepad") }
                RowLayout {
                    Rectangle { width: 10; height: 10; radius: 5; color: Pad.connected ? "#4caf50" : "#555" }
                    Label {
                        text: Pad.connected ? Pad.name : qsTr("No gamepad")
                        color: "#d6dae2"
                        elide: Text.ElideRight
                        Layout.fillWidth: true
                    }
                    Label {
                        text: "ⓘ"
                        color: "#8a93a3"
                        HoverHandler { id: padHelpHover }
                        ToolTip.visible: padHelpHover.hovered
                        ToolTip.text: qsTr("D-pad: x / y    face top / bottom: z\n")
                                      + qsTr("hold L2: roll / pitch / yaw instead\n")
                                      + qsTr("face left / right: gripper    L1 / R1: rail")
                    }
                }
            }

            // ------------------------------------------------ rail
            ColumnLayout {
                Layout.leftMargin: 14
                Layout.rightMargin: 14
                Layout.fillWidth: true
                spacing: 6
                Section { text: qsTr("Rail") }
                RowLayout {
                    ComboBox {
                        id: railPortBox
                        Layout.fillWidth: true
                        editable: true
                        enabled: !Studio.railOpen
                        model: Studio.railPorts()
                        Component.onCompleted: editText = Studio.defaultRailPort()
                        onPressedChanged: if (pressed) {
                            const t = editText
                            model = Studio.railPorts()
                            editText = t
                        }
                    }
                    Button {
                        text: Studio.railOpen ? qsTr("Disconnect") : qsTr("Connect")
                        onClicked: Studio.railOpen ? Studio.disconnectRail() : Studio.connectRail(railPortBox.editText)
                    }
                }
                RowLayout {
                    Rectangle {
                        width: 10; height: 10; radius: 5
                        color: !Studio.railOpen ? "#555" : Studio.railReady ? "#4caf50" : "#d9a53d"
                    }
                    Label {
                        text: !Studio.railOpen ? qsTr("No microcontroller connected")
                            : Studio.railReady ? qsTr("Rail Uno: L1 / R1 and z / x move the carriage")
                            : qsTr("Rail Uno restarting…")
                        color: "#d6dae2"
                        wrapMode: Text.Wrap
                        Layout.fillWidth: true
                    }
                }
            }

            // ------------------------------------------------ joints
            ColumnLayout {
                Layout.leftMargin: 10
                Layout.rightMargin: 10
                spacing: 2
                Section { text: qsTr("Joints"); Layout.leftMargin: 4 }
                Repeater {
                    model: [1, 2, 3, 4, 5, 6, 7, 0]
                    DofRow {
                        required property int modelData
                        dof: modelData
                        Layout.fillWidth: true
                        selected: panel.selectedDof === modelData
                        hovered: panel.hoverDof === modelData
                        enabledForInput: !Studio.inputLocked
                        onPicked: panel.dofPicked(modelData)
                    }
                }
                RowLayout {
                    Layout.leftMargin: 8
                    Layout.rightMargin: 8
                    Label { text: qsTr("Speed"); color: "#d6dae2"; Layout.preferredWidth: Language.code === "ka" ? 80 : 54 }
                    RelativeSlider {
                        Layout.fillWidth: true
                        from: 0.05; to: 1.0
                        enabled: !Studio.inputLocked
                        value: Studio.speedScale
                        onDragTo: (v) => Studio.speedScale = v
                    }
                    Label {
                        text: Math.round(Studio.speedScale * 100) + " %"
                        color: "#d6dae2"
                        Layout.preferredWidth: 62
                        horizontalAlignment: Text.AlignRight
                    }
                }
                Button {
                    text: qsTr("Home (all joints 0)")
                    Layout.leftMargin: 8
                    enabled: !Studio.inputLocked
                    onClicked: Studio.backToStart()
                }
            }

            // ------------------------------------------------ record
            ColumnLayout {
                Layout.leftMargin: 14
                Layout.rightMargin: 14
                spacing: 6
                Section { text: qsTr("Teach") }
                RowLayout {
                    Button {
                        id: recButton
                        text: Studio.recording ? qsTr("■  Stop recording") : qsTr("●  Start recording")
                        Layout.fillWidth: true
                        enabled: Studio.recording || (!Studio.inputLocked && (!Studio.live || Studio.linkAlive))
                        palette.button: Studio.recording ? "#2e7d32" : "#c62828"
                        palette.buttonText: "white"
                        onClicked: {
                            if (Studio.recording) {
                                Studio.stopRecording()
                                if (Studio.hasPendingTake)
                                    panel.saveRequested()
                            } else {
                                Studio.startRecording()
                            }
                        }
                    }
                    Label {
                        visible: Studio.recording
                        color: "#ff8a80"
                        font.family: "monospace"
                        text: (Studio.recordRows / 250).toFixed(2) + " s"
                    }
                }
                // Teach IRL: recording saves the real arm's measured motion; unchecked, the model's.
                CheckBox {
                    id: irlBox
                    text: qsTr("Teach IRL")
                    checked: Studio.live
                    enabled: !Studio.recording
                    onClicked: {
                        Studio.live = !Studio.live
                        checked = Qt.binding(() => Studio.live)
                    }
                }
            }

            // ------------------------------------------------ takes
            ColumnLayout {
                Layout.leftMargin: 14
                Layout.rightMargin: 14
                Layout.bottomMargin: 14
                spacing: 6
                Section { text: qsTr("Saved takes") }
                RowLayout {
                    Label {
                        text: Studio.takesDir
                        color: "#8a93a3"
                        font.pixelSize: 11
                        elide: Text.ElideMiddle
                        Layout.fillWidth: true
                    }
                    Button { enabled: !Studio.executing; text: qsTr("Folder…"); onClicked: folderDialog.open() }
                    Button { text: "↻"; onClicked: Studio.refreshTakes() }
                }
                ListView {
                    id: takeList
                    Layout.fillWidth: true
                    Layout.preferredHeight: Math.min(contentHeight, 220)
                    clip: true
                    model: Studio.takes
                    delegate: ItemDelegate {
                        required property string modelData
                        width: takeList.width
                        height: 30
                        text: modelData
                        highlighted: Studio.loadedTake === modelData
                        enabled: !Studio.executing && !Studio.confirming && !Studio.recording
                        onClicked: Studio.loadTake(modelData)
                    }
                    Label {
                        visible: takeList.count === 0
                        text: qsTr("No Traj_*.csv here yet.")
                        color: "#8a93a3"
                    }
                }
            }
        }
    }

    FolderDialog {
        id: folderDialog
        currentFolder: "file:///" + Studio.takesDir
        onAccepted: Studio.takesDir = Studio.urlToPath(selectedFolder)
    }
}
