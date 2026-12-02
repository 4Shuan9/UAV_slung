// Codex-generated visibility controls for the Gazebo trajectory overlays.
import QtQuick 2.9
import QtQuick.Controls 2.2
import QtQuick.Layouts 1.3

Item {
    anchors.fill: parent

    ButtonGroup { id: trailButtons }

    RowLayout {
        anchors.fill: parent
        anchors.leftMargin: 10
        anchors.rightMargin: 8

        Label {
            text: "Trail"
            Layout.fillWidth: true
        }

        Button {
            text: "On"
            checkable: true
            checked: SlungTrail.showTrail
            ButtonGroup.group: trailButtons
            Layout.preferredWidth: 58
            onClicked: SlungTrail.showTrail = true
        }

        Button {
            text: "Off"
            checkable: true
            checked: !SlungTrail.showTrail
            ButtonGroup.group: trailButtons
            Layout.preferredWidth: 58
            onClicked: SlungTrail.showTrail = false
        }
    }
}
