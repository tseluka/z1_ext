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

    Dialog {
        id: replayDialog
        objectName: "replayDialog"
        title: qsTr("Play on arm?")
        modal: true
        focus: true
        width: Math.min(440, win.width - 24)
        anchors.centerIn: Overlay.overlay
        closePolicy: Popup.CloseOnEscape
        onClosed: Studio.confirmReplay(false)
        contentItem: Label {
            text: qsTr("Run %1 on %2 from the first pose at recorded speed? The arm and gripper will move. The rail will stay still.")
                .arg(Studio.loadedTake).arg(Studio.linkHost)
            wrapMode: Text.Wrap
        }
        footer: RowLayout {
            Item { Layout.fillWidth: true }
            Button { text: qsTr("Cancel"); onClicked: Studio.confirmReplay(false) }
            Button {
                objectName: "confirmArmReplay"
                text: qsTr("Play on arm")
                palette.button: "#c62828"
                palette.buttonText: "white"
                onClicked: Studio.confirmReplay(true)
                Layout.rightMargin: 12
            }
        }
        Connections {
            target: Studio
            function onPlaybackChanged() {
                if (Studio.confirming) replayDialog.open()
                else replayDialog.close()
            }
        }
    }
    Shortcut { sequence: "Escape"; enabled: Studio.executing; onActivated: Studio.stopReplay() }

    // Real calibration makes z1_ctrl take the arm's current pose as its zero: ask first.
    Dialog {
        id: calibDialog
        property bool goesPassive: false
        title: qsTr("Calibrate the arm?")
        modal: true
        anchors.centerIn: Overlay.overlay
        width: 380
        contentItem: Label {
            text: (calibDialog.goesPassive ? qsTr("The arm goes limp (PASSIVE) first: support it. ") : "")
                  + qsTr("z1_ctrl then takes the arm's current pose as zero. Only do this with the arm in its calibration pose.")
            wrapMode: Text.Wrap
        }
        footer: RowLayout {
            spacing: 8
            Item { Layout.fillWidth: true }
            Button { text: qsTr("Cancel"); onClicked: calibDialog.close(); Layout.bottomMargin: 12 }
            Button {
                text: qsTr("Calibrate")
                palette.button: "#c62828"
                palette.buttonText: "white"
                onClicked: { calibDialog.close(); Studio.calibrate(true) }
                Layout.rightMargin: 12
                Layout.bottomMargin: 12
            }
        }
    }
    Shortcut { sequence: "Ctrl+Q"; onActivated: Qt.quit() }

    Shortcut {
        sequence: "Ctrl+S"
        autoRepeat: false
        enabled: !Studio.executing && !Studio.confirming && !settingsDialog.visible && !saveDialog.visible && !calibDialog.visible
        onActivated: settingsDialog.open()
    }
    Dialog {
        id: settingsDialog
        objectName: "settingsDialog"
        title: qsTr("Settings")
        anchors.centerIn: Overlay.overlay
        width: 360
        modal: true
        focus: true
        closePolicy: Popup.CloseOnEscape
        onAboutToShow: KeyJog.setSuspended(true)
        onClosed: KeyJog.setSuspended(false)
        contentItem: RowLayout {
            spacing: 16
            Label { text: qsTr("Language") }
            ComboBox {
                objectName: "languageSelector"
                Layout.fillWidth: true
                model: ["English", "ქართული"]
                currentIndex: Language.code === "ka" ? 1 : 0
                onActivated: index => Language.code = index === 1 ? "ka" : "en"
            }
        }
        footer: RowLayout {
            Item { Layout.fillWidth: true }
            Button {
                text: qsTr("Close")
                onClicked: settingsDialog.close()
                Layout.rightMargin: 12
                Layout.bottomMargin: 12
            }
        }
    }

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
                    text: qsTr("Could not load the model:\n%1").arg(Studio.loadError)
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
                        text: qsTr("● REC  %1 s").arg((Studio.recordRows / 250).toFixed(2))
                    }
                }
            }

            // playback bar for a loaded take
            Rectangle {
                visible: Studio.loadedTake !== ""
                Layout.fillWidth: true
                Layout.preferredHeight: 88
                color: "#16181d"
                Column {
                    anchors.fill: parent
                    anchors.leftMargin: 10
                    anchors.rightMargin: 10
                    spacing: 0
                    RowLayout {
                        width: parent.width
                        height: 44
                        Label {
                            text: Studio.loadedTake
                            Layout.maximumWidth: 110
                            font.pixelSize: 13
                            elide: Text.ElideMiddle
                        }
                        Slider {
                            Layout.fillWidth: true
                            Layout.preferredWidth: 40
                            Layout.minimumWidth: 24
                            enabled: !Studio.executing && !Studio.confirming
                            from: 0
                            to: Math.max(Studio.playDuration, 0.004)
                            value: Studio.playPosition
                            onMoved: Studio.seek(value)
                        }
                        Label {
                            font.family: "monospace"
                            font.pixelSize: 13
                            text: qsTr("%1 / %2 s").arg(Studio.playPosition.toFixed(2)).arg(Studio.playDuration.toFixed(2))
                        }
                    }
                    RowLayout {
                        width: parent.width
                        height: 44
                        Button {
                            font.pixelSize: 13
                            Layout.preferredHeight: 36
                            visible: !Studio.executing
                            text: Studio.playing ? qsTr("Pause") : qsTr("Preview")
                            onClicked: Studio.playing ? Studio.pause() : Studio.play()
                        }
                        Button {
                            font.pixelSize: 13
                            Layout.preferredHeight: 36
                            visible: Studio.linkOpen && Studio.previewVisible
                            text: qsTr("Live view")
                            onClicked: Studio.endPreview()
                        }
                        Item { Layout.fillWidth: true }
                        Button {
                            font.pixelSize: 13
                            Layout.preferredHeight: 36
                            objectName: "runTake"
                            visible: Studio.linkOpen && !Studio.previewVisible
                            enabled: Studio.executing || Studio.linkAlive
                            text: Studio.executing ? qsTr("Stop") : qsTr("Play on arm")
                            palette.button: Studio.executing ? "#c62828" : "#275f99"
                            palette.buttonText: "white"
                            onClicked: Studio.executing ? Studio.stopReplay() : Studio.requestReplay()
                        }
                        Button {
                            font.pixelSize: 13
                            Layout.preferredHeight: 36
                            visible: !Studio.executing
                            text: "×"
                            Layout.preferredWidth: 36
                            Accessible.name: qsTr("Close")
                            ToolTip.visible: hovered
                            ToolTip.text: qsTr("Close")
                            onClicked: Studio.closeTake()
                        }
                    }
                }
            }

            // notices
            Rectangle {
                Layout.fillWidth: true
                Layout.preferredHeight: Math.max(26, notice.implicitHeight + 8)
                color: "#121418"
                Label {
                    id: notice
                    width: parent.width - 24
                    wrapMode: Text.Wrap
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
            Layout.preferredWidth: Language.code === "ka" ? 374 : 330
            Layout.fillHeight: true
            selectedDof: win.selectedDof
            hoverDof: robotView.hoverDof
            onDofPicked: (d) => win.selectedDof = d
            onSaveRequested: saveDialog.openForTake()
        }
    }

    SaveTakeDialog { id: saveDialog }
}
