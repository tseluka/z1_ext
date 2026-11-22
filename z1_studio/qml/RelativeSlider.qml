// A slider that never jumps to the click: pressing moves nothing, dragging changes the value by
// the distance dragged (full width = full range). The handle shows `value`, which the owner binds
// to the real joint value, so it moves only as fast as the joint does.
import QtQuick
import QtQuick.Controls

Item {
    id: root
    property real from: 0
    property real to: 1
    property real value: 0
    readonly property bool pressed: area.pressed
    signal dragTo(real v)
    signal pressStarted()
    signal released()

    implicitWidth: track.implicitWidth
    implicitHeight: track.implicitHeight

    Slider {
        id: track
        anchors.fill: parent
        from: root.from
        to: root.to
        value: root.value
        enabled: root.enabled
        wheelEnabled: false
        focusPolicy: Qt.NoFocus
    }

    MouseArea {
        id: area
        anchors.fill: parent
        enabled: root.enabled
        preventStealing: true
        property real x0: 0
        property real v0: 0
        onPressed: (m) => {
            x0 = m.x
            v0 = root.value
            root.pressStarted()
        }
        onPositionChanged: (m) => {
            const span = Math.max(track.availableWidth, 1)
            root.dragTo(v0 + (m.x - x0) / span * (root.to - root.from))
        }
        onReleased: root.released()
        onCanceled: root.released()
        onWheel: (w) => w.accepted = true
    }
}
