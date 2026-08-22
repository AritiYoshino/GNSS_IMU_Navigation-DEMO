#pragma once

namespace nav {

// Application-layer facade: owns CLI/configuration and batch publication.
// Core navigation algorithms stay independent of process concerns.
class NavigationApplication {
 public:
  int run(int argc, char** argv) const;
};

}  // namespace nav
