// Asks for the name of the take just recorded; Cancel offers to discard it.
import QtQuick
import QtQuick.Controls
import QtQuick.Layouts
import Z1Studio.Core

Dialog {
    id: dlg
    title: "Save take"
    modal: true
    anchors.centerIn: Overlay.overlay
    width: 380
    closePolicy: Popup.NoAutoClose
    property string error: ""
    property bool confirmOverwrite: false
    property bool confirmDiscard: false

    function openForTake() {
        error = ""
        confirmOverwrite = false
        confirmDiscard = false
        nameField.text = ""
        open()
        nameField.forceActiveFocus()
    }

    function trySave() {
        const r = Studio.saveTake(nameField.text, confirmOverwrite)
        if (r === "") {
            close()
        } else if (r === "exists") {
            confirmOverwrite = true
            error = `Traj_${nameField.text.trim()}.csv exists. Press Save again to overwrite.`
        } else {
            error = r
        }
    }

    contentItem: ColumnLayout {
        spacing: 10
        Label {
            text: `Recorded ${Studio.pendingSeconds().toFixed(2)} s. Name of this record:`
            wrapMode: Text.Wrap
            Layout.fillWidth: true
        }
        TextField {
            id: nameField
            Layout.fillWidth: true
            placeholderText: "letters, digits, _ and -"
            validator: RegularExpressionValidator { regularExpression: /[A-Za-z0-9_-]*/ }
            onTextChanged: { dlg.confirmOverwrite = false; dlg.confirmDiscard = false; dlg.error = "" }
            onAccepted: dlg.trySave()
        }
        Label {
            text: `Saved as Traj_${nameField.text || "<name>"}.csv in ${Studio.takesDir}`
            color: "#8a93a3"
            font.pixelSize: 11
            wrapMode: Text.WrapAnywhere
            Layout.fillWidth: true
        }
        Label {
            visible: nameField.text.length > 10
            text: "SDK teachRepeat() only takes names up to 10 characters (keys 7/8 are fine)."
            color: "#d9a53d"
            font.pixelSize: 11
            wrapMode: Text.Wrap
            Layout.fillWidth: true
        }
        Label {
            visible: dlg.error !== "" || dlg.confirmDiscard
            text: dlg.confirmDiscard ? "Discard this take? Press Discard again." : dlg.error
            color: "#ff8a80"
            wrapMode: Text.Wrap
            Layout.fillWidth: true
        }
    }

    // Plain buttons, not DialogButtonBox roles: those close the dialog before the name is checked.
    footer: RowLayout {
        spacing: 8
        Item { Layout.fillWidth: true }
        Button {
            text: dlg.confirmDiscard ? "Discard" : "Cancel"
            onClicked: {
                if (dlg.confirmDiscard) {
                    Studio.discardTake()
                    dlg.close()
                } else {
                    dlg.confirmDiscard = true
                }
            }
        }
        Button {
            text: "Save"
            highlighted: true
            enabled: nameField.text.trim().length > 0
            onClicked: dlg.trySave()
            Layout.rightMargin: 12
            Layout.bottomMargin: 12
        }
    }
}
