<!--
 * @Author: error: error: git config user.name & please set dead value or install git && error: git config user.email & please set dead value or install git & please set dead value or install git
 * @Date: 2025-11-08 23:09:16
 * @LastEditors: error: error: git config user.name & please set dead value or install git && error: git config user.email & please set dead value or install git & please set dead value or install git
 * @LastEditTime: 2025-11-09 11:30:57
 * @FilePath: /simple_vel/README.md
 * @Description: 这是默认设置,请设置`customMade`, 打开koroFileHeader查看配置 进行设置: https://github.com/OBKoro1/koro1FileHeader/wiki/%E9%85%8D%E7%BD%AE
-->
这是一个极简的局部速度规划方案，不考虑避障，根据当前的定位及局部终点，局部终点可以根据局部地图和全局引导线确定，发布一个指向局部终点的vel，供机器人使用。

订阅定位位姿，该位姿是相对于全局定位点云地图的位姿，同时订阅局部地图grid_map（已知该地图与激光雷达的相对位姿），根据全局引导线（其是在全局地形高程图上规划的），以及全局地形地图到全局定位点云地图的相对位姿，可以将全局引导线转到局部地图下，通过此即可得到局部终点。