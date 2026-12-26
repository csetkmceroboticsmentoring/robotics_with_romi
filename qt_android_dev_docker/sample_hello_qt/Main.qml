import QtQuick
import QtQuick.Controls
import QtQuick.Layouts

ApplicationWindow {
    id: window
    width: 360
    height: 640
    visible: true
    title: qsTr("Hello Qt Android")
    color: "#101820"

    property int counter: 0

    Column {
        anchors.centerIn: parent
        spacing: 20

        Label {
            anchors.horizontalCenter: parent.horizontalCenter
            text: qsTr("Qt 6 on Android")
            color: "#f2f2f2"
            font.pixelSize: 28
        }

        Label {
            anchors.horizontalCenter: parent.horizontalCenter
            text: window.counter
            color: "#9ad1d4"
            font.pixelSize: 48
        }

        RowLayout {
            anchors.horizontalCenter: parent.horizontalCenter
            spacing: 16

            Button {
                text: qsTr("Decrement")
                Layout.preferredWidth: 120
                Layout.preferredHeight: 48
                onClicked: window.counter -= 1
            }

            Button {
                text: qsTr("Increment")
                Layout.preferredWidth: 120
                Layout.preferredHeight: 48
                onClicked: window.counter += 1
            }
        }
    }
}
