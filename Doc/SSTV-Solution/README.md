esp32-cam-sstv-todo.ino中有三处TODO：
1.第188行、194行、200行，你需要实现由RGB值计算Y/Cr/Cb的过程。计算公式可以参考SSTV讲义.docx。
2.第275行，你需要实现根据PCW查表逻辑。（即如何从PCW中提取查表的下标）
3.第285行，你需要填充正确顺序的SSTV发送逻辑。SSTVseq-unsequenced.ino中有一些打乱顺序的case，分别对应了一次SSTV发送的不同阶段，你需要对照代码和SSTV整体结构（SSTV讲义.docx中有表格形式的SSTV整体结构），将SSTVseq-unsequenced.ino中以TODO_开头的所有变量替换为具体的值，完成所有case的排序及跳转关系。

将esp32-cam-sstv-todo.ino中的前两处todo补充完整，将排序后的所有case插入第三处todo中，即可得到完整的ino文件。
将完整的ino文件和sin256.h置于单独的文件夹下，即可直接烧录进ESP32CAM模块中。