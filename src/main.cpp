#include "slam_system/core.hpp"
#include <iostream>
int main() {
  std::cout << slam_system::status() << '\n';
  return 0;
}
