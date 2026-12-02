import QtQuick
import QtQuick.Controls
import QtQuick.Layouts
import OpenArm
import "../components"

Flickable {
    contentWidth: width
    contentHeight: column.implicitHeight
    clip: true
    boundsBehavior: Flickable.StopAtBounds

    ColumnLayout {
        id: column
        width: parent.width
        spacing: 14

        Text {
            text: "每一步都直接覆盖当前配置，不另存备份。写入后下次启动生效。"
            color: Theme.muted
            font.pixelSize: 14
            wrapMode: Text.WordWrap
            Layout.fillWidth: true
        }

        Card {
            Layout.fillWidth: true
            RowLayout {
                Layout.fillWidth: true
                spacing: 14
                Rectangle {
                    width: 32
                    height: 32
                    radius: 16
                    color: Theme.accentBg
                    Text { anchors.centerIn: parent; text: "1"; color: Theme.accent; font.bold: true }
                }
                ColumnLayout {
                    Layout.fillWidth: true
                    spacing: 4
                    Text { text: "使用 URDF 初值"; color: Theme.ink; font.pixelSize: 16; font.bold: true }
                    Text {
                        text: "不动臂。把质量、质心和关节修正恢复为模型基准，前馈增益设为 0.95。夹爪、相机和摩擦保留。"
                        color: Theme.muted
                        font.pixelSize: 13
                        wrapMode: Text.WordWrap
                        Layout.fillWidth: true
                    }
                }
                ActionButton {
                    text: "写入初值"
                    enabled: console.canMaintain
                    onClicked: console.seedGravity()
                }
            }
        }

        Card {
            Layout.fillWidth: true
            RowLayout {
                Layout.fillWidth: true
                spacing: 14
                Rectangle {
                    width: 32
                    height: 32
                    radius: 16
                    color: "#e0f2fe"
                    Text { anchors.centerIn: parent; text: "2"; color: Theme.primary; font.bold: true }
                }
                ColumnLayout {
                    Layout.fillWidth: true
                    spacing: 4
                    Text { text: "自动微调"; color: Theme.ink; font.pixelSize: 16; font.bold: true }
                    Text {
                        text: "机械臂会运动。默认 18 姿态快速微调；34 姿态完整采集包含近伸肘侧举 60° 和 90°。保留双向接近及独立验证，只调整倍率/偏置。时长随停稳情况变化，需要勾选安全确认。"
                        color: Theme.muted
                        font.pixelSize: 13
                        wrapMode: Text.WordWrap
                        Layout.fillWidth: true
                    }
                }
                ComboBox {
                    id: calibrationProfile
                    objectName: "calibrationProfile"
                    Layout.preferredWidth: 200
                    model: ["快速微调 · 18 姿态", "完整采集 · 34 姿态"]
                    enabled: console.canMaintain
                }
                ActionButton {
                    text: "开始微调"
                    tone: "primary"
                    enabled: console.canMaintain
                    onClicked: console.autoCalib(calibrationProfile.currentIndex === 0 ? "quick" : "full")
                }
            }
            Flow {
                Layout.fillWidth: true
                spacing: 8
                CheckBox {
                    text: "左臂已装相机"
                    checked: console.accessoryState.left.present
                    enabled: console.canMaintain
                    onClicked: console.setAccessoryPresent("left", checked)
                }
                CheckBox {
                    text: "右臂已装相机"
                    checked: console.accessoryState.right.present
                    enabled: console.canMaintain
                    onClicked: console.setAccessoryPresent("right", checked)
                }
            }
        }

        Card {
            Layout.fillWidth: true
            RowLayout {
                Layout.fillWidth: true
                spacing: 14
                Rectangle {
                    width: 32
                    height: 32
                    radius: 16
                    color: "#ecfdf5"
                    Text { anchors.centerIn: parent; text: "3"; color: Theme.success; font.bold: true }
                }
                ColumnLayout {
                    Layout.fillWidth: true
                    spacing: 4
                    Text { text: "惯量标定"; color: Theme.ink; font.pixelSize: 16; font.bold: true }
                    Text {
                        text: "不动臂。用完整采集（34 姿态）的两侧日志辨识质量与质心。先看误差预览，确认后才写入。"
                        color: Theme.muted
                        font.pixelSize: 13
                        wrapMode: Text.WordWrap
                        Layout.fillWidth: true
                    }
                }
                ActionButton {
                    text: "辨识惯量"
                    enabled: console.canMaintain
                    onClicked: console.identifyGravity()
                }
            }
        }


        Card {
            Layout.fillWidth: true
            RowLayout {
                Layout.fillWidth: true
                spacing: 14
                Rectangle {
                    width: 32
                    height: 32
                    radius: 16
                    color: "#fef3c7"
                    Text { anchors.centerIn: parent; text: "4"; color: "#b45309"; font.bold: true }
                }
                ColumnLayout {
                    Layout.fillWidth: true
                    spacing: 4
                    Text { text: "摩擦辨识"; color: Theme.ink; font.pixelSize: 16; font.bold: true }
                    Text {
                        text: "双臂先进入采样姿态。每轴三档恒速，每档往返三次；用独立往返验证库仑与黏性摩擦，预览后确认写入。在拖动示教页可随时启用或退出摩擦补偿。需要勾选安全确认。"
                        color: Theme.muted
                        font.pixelSize: 13
                        wrapMode: Text.WordWrap
                        Layout.fillWidth: true
                    }
                }
                ComboBox {
                    id: frictionScope
                    model: ["两臂全部关节", "仅两侧 J5"]
                    enabled: console.canMaintain
                }
                ActionButton {
                    text: "辨识摩擦"
                    tone: "primary"
                    enabled: console.canMaintain
                    onClicked: console.identifyFriction(frictionScope.currentIndex === 1)
                }
            }
        }

    }
}
