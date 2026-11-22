import QtQuick
import QtQuick.Controls
import QtQuick.Layouts
import Z1Studio.Core

ApplicationWindow {
    id: win
    width: 1360
    height: 820
    visible: true
    title: "Z1 Studio"
    color: "#1a1c21"
    palette.window: "#16181d"
    palette.windowText: "#d6dae2"
    palette.base: "#22252c"
    palette.text: "#e6e9ef"
    palette.button: "#2b2f38"
    palette.buttonText: "#e6e9ef"
    palette.highlight: "#3d7bd9"
    palette.highlightedText: "white"
    palette.mid: "#3a3f4a"
    palette.dark: "#3a3f4a"
    palette.light: "#4a505c"
    palette.placeholderText: "#6b7280"

    property int selectedDof: 1

    // Keyboard jog (q/a … y/h, ↓/↑, x/z) is handled in C++ (src/KeyJog.cpp); show which joint moves.
    Connections {
        target: Studio
        function onJogStarted(dof) { win.selectedDof = dof }
        function onConfirmCalibration(goesPassive) { calibDialog.goesPassive = goesPassive; calibDialog.open() }
    }

    // Real calibration makes z1_ctrl take the arm's current pose as its zero: ask first.
    Dialog {
        id: calibDialog
        property bool goesPassive: false
        title: "Calibrate the arm?"
        modal: true
        anchors.centerIn: Overlay.overlay
        width: 380
        contentItem: Label {
            text: (calibDialog.goesPassive ? "The arm goes limp (PASSIVE) first: support it. " : "")
                  + "z1_ctrl then takes the arm's current pose as zero. Only do this with the arm in its calibration pose."
            wrapMode: Text.Wrap
        }
        footer: RowLayout {
            spacing: 8
            Item { Layout.fillWidth: true }
            Button { text: "Cancel"; onClicked: calibDialog.close(); Layout.bottomMargin: 12 }
            Button {
                text: "Calibrate"
                palette.button: "#c62828"
                palette.buttonText: "white"
                onClicked: { calibDialog.close(); Studio.calibrate(true) }
                Layout.rightMargin: 12
                Layout.bottomMargin: 12
            }
        }
    }
    Shortcut { sequence: "Ctrl+Q"; onActivated: Qt.quit() }

    RowLayout {
        anchors.fill: parent
        spacing: 0

        ColumnLayout {
            Layout.fillWidth: true
            Layout.fillHeight: true
            spacing: 0

            RobotView {
                id: robotView
                objectName: "robotView"
                Layout.fillWidth: true
                Layout.fillHeight: true
                selectedDof: win.selectedDof
                onDofPicked: (d) => win.selectedDof = d
                focus: true

                Label {
                    visible: !Studio.ready
                    anchors.centerIn: parent
                    color: "#ff8a80"
                    text: "Could not load the model:\n" + Studio.loadError
                }
                Rectangle {
                    visible: Studio.recording
                    anchors.top: parent.top
                    anchors.horizontalCenter: parent.horizontalCenter
                    anchors.topMargin: 12
                    width: recText.implicitWidth + 20
                    height: 28
                    radius: 4
                    color: "#c62828"
                    Text {
                        id: recText
                        anchors.centerIn: parent
                        color: "white"
                        font.bold: true
                        text: "● REC  " + (Studio.recordRows / 250).toFixed(2) + " s"
                    }
                }
            }

            // playback bar for a loaded take
            Rectangle {
                visible: Studio.loadedTake !== ""
                Layout.fillWidth: true
                Layout.preferredHeight: 48
                color: "#16181d"
                RowLayout {
                    anchors.fill: parent
                    anchors.leftMargin: 12
                    anchors.rightMargin: 12
                    spacing: 10
                    Button {
                        text: Studio.playing ? "❚❚" : "▶"
                        onClicked: Studio.playing ? Studio.pause() : Studio.play()
                    }
                    Label { text: "Traj_" + Studio.loadedTake + ".csv"; color: "#d6dae2" }
                    Slider {
                        Layout.fillWidth: true
                        from: 0
                        to: Math.max(Studio.playDuration, 0.004)
                        value: pressed ? value : Studio.playPosition
                        onMoved: Studio.seek(value)
                    }
                    Label {
                        font.family: "monospace"
                        color: "#d6dae2"
                        text: Studio.playPosition.toFixed(2) + " / " + Studio.playDuration.toFixed(2) + " s"
                    }
                    Button { text: "Close"; onClicked: Studio.closeTake() }
                }
            }

            // notices
            Rectangle {
                Layout.fillWidth: true
                Layout.preferredHeight: 26
                color: "#121418"
                Label {
                    id: notice
                    anchors.verticalCenter: parent.verticalCenter
                    anchors.left: parent.left
                    anchors.leftMargin: 12
                    color: "#d6dae2"
                    font.pixelSize: 12
                    text: ""
                }
                Timer { id: noticeTimer; interval: 8000; onTriggered: notice.text = "" }
                Connections {
                    target: Studio
                    function onNotice(text) { notice.text = text; noticeTimer.restart() }
                }
            }
        }

        SidePanel {
            Layout.preferredWidth: 330
            Layout.fillHeight: true
            selectedDof: win.selectedDof
            hoverDof: robotView.hoverDof
            onDofPicked: (d) => win.selectedDof = d
            onSaveRequested: saveDialog.openForTake()
        }
    }

    SaveTakeDialog { id: saveDialog }
}
