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
        property string host: "127.0.0.1"
    }

    component Section: Label {
        color: "#8a93a3"
        font.pixelSize: 11
        font.bold: true
        font.capitalization: Font.AllUppercase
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

            // ------------------------------------------------ joints
            ColumnLayout {
                Layout.leftMargin: 10
                Layout.rightMargin: 10
                spacing: 2
                Section { text: "Joints"; Layout.leftMargin: 4 }
                Repeater {
                    model: [1, 2, 3, 4, 5, 6, 7, 0]
                    DofRow {
                        required property int modelData
                        dof: modelData
                        Layout.fillWidth: true
                        selected: panel.selectedDof === modelData
                        hovered: panel.hoverDof === modelData
                        enabledForInput: !Studio.playing && (!Studio.live || modelData === 0 || Studio.controlling)
                        onPicked: panel.dofPicked(modelData)
                    }
                }
                RowLayout {
                    Layout.leftMargin: 8
                    Layout.rightMargin: 8
                    Label { text: "Speed"; color: "#d6dae2"; Layout.preferredWidth: 54 }
                    Slider {
                        Layout.fillWidth: true
                        from: 0.05; to: 1.0
                        value: Studio.speedScale
                        onMoved: Studio.speedScale = value
                    }
                    Label {
                        text: Math.round(Studio.speedScale * 100) + " %"
                        color: "#d6dae2"
                        Layout.preferredWidth: 62
                        horizontalAlignment: Text.AlignRight
                    }
                }
                Button {
                    text: "Home (all joints 0)"
                    Layout.leftMargin: 8
                    enabled: !Studio.playing && (!Studio.live || Studio.linkAlive)
                    onClicked: Studio.backToStart()
                }
            }

            // ------------------------------------------------ record
            ColumnLayout {
                Layout.leftMargin: 14
                Layout.rightMargin: 14
                spacing: 6
                Section { text: "Teach" }
                RowLayout {
                    Button {
                        id: recButton
                        text: Studio.recording ? "■  Stop recording" : "●  Start recording"
                        Layout.fillWidth: true
                        enabled: Studio.recording || (!Studio.playing && (!Studio.live || Studio.linkAlive))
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
                // Simulation: record in Z1 Studio only. Real: also drive z1_ctrl / sim_ctrl over UDP.
                RowLayout {
                    spacing: 6
                    Layout.fillWidth: true
                    Repeater {
                        model: ["Simulation", "Real"]
                        Button {
                            required property int index
                            required property string modelData
                            readonly property bool active: (index === 1) === Studio.live
                            text: modelData
                            Layout.fillWidth: true
                            font.bold: active
                            enabled: !Studio.recording
                            palette.button: active ? "#3d7bd9" : "#2b2f38"
                            palette.buttonText: active ? "white" : "#aab2c0"
                            onClicked: Studio.live = (index === 1)
                        }
                    }
                }
                ColumnLayout {
                    visible: Studio.live
                    Layout.fillWidth: true
                    spacing: 6
                    RowLayout {
                        TextField {
                            id: hostField
                            Layout.fillWidth: true
                            text: settings.host
                            enabled: !Studio.linkOpen
                            placeholderText: "controller IP"
                        }
                        Button {
                            text: Studio.linkOpen ? "Disconnect" : "Connect"
                            onClicked: {
                                if (Studio.linkOpen) {
                                    Studio.disconnectLink()
                                } else if (Studio.connectLink(hostField.text)) {
                                    settings.host = hostField.text
                                }
                            }
                        }
                    }
                    RowLayout {
                        Rectangle {
                            width: 10; height: 10; radius: 5
                            color: !Studio.linkOpen ? "#555" : !Studio.linkAlive ? "#d9a53d"
                                 : Studio.controlling ? "#4caf50" : "#3d7bd9"
                        }
                        Label { text: Studio.linkStatus; color: "#d6dae2"; Layout.fillWidth: true; wrapMode: Text.Wrap }
                    }
                    RowLayout {
                        Button {
                            text: "Take control"
                            enabled: Studio.linkAlive && !Studio.controlling
                            highlighted: enabled
                            Layout.fillWidth: true
                            onClicked: Studio.takeControl()
                        }
                        Button {
                            text: "Release"
                            enabled: Studio.controlling
                            Layout.fillWidth: true
                            onClicked: Studio.releaseControl()
                        }
                    }
                }
            }

            // ------------------------------------------------ takes
            ColumnLayout {
                Layout.leftMargin: 14
                Layout.rightMargin: 14
                Layout.bottomMargin: 14
                spacing: 6
                Section { text: "Saved takes" }
                RowLayout {
                    Label {
                        text: Studio.takesDir
                        color: "#8a93a3"
                        font.pixelSize: 11
                        elide: Text.ElideMiddle
                        Layout.fillWidth: true
                    }
                    Button { text: "Folder…"; onClicked: folderDialog.open() }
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
                        enabled: !Studio.live && !Studio.recording
                        onClicked: Studio.loadTake(modelData)
                    }
                    Label {
                        visible: takeList.count === 0
                        text: "No Traj_*.csv here yet."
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
