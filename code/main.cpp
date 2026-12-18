#include <iostream>
#include "ui/UI.hpp"

int main() {
    NRenderer::UI ui{1600, 900, "NRenderer - Computer Graphics Experiment 1"};
    try {
        ui.init();
        ui.run();
    } catch (const std::exception& e) {
        std::cerr << e.what() << std::endl;
        return 1;
    } catch (const char* e) {
        std::cerr << e << std::endl;
        return 1;
    }
    return 0;
}
