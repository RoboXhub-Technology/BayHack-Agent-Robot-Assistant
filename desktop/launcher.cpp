// Native Jetson launcher. Application features stay editable in bayhack/*.py.
#include <cstdlib>
#include <cstdio>
#include <filesystem>
#include <iostream>
#include <string>
#include <vector>
#include <unistd.h>

#ifndef BAYHACK_SOURCE_DIR
#define BAYHACK_SOURCE_DIR "."
#endif

int main(int argc, char **argv) {
    namespace fs = std::filesystem;
    const char *overrideRoot = std::getenv("BAYHACK_ROOT");
    fs::path root = overrideRoot ? fs::path(overrideRoot) : fs::path(BAYHACK_SOURCE_DIR);
    fs::path script = root / "scripts" / "rs_desktop.sh";
    if (!fs::is_regular_file(script)) {
        std::cerr << "BayHack source not found. Set BAYHACK_ROOT to the repository.\n";
        return 1;
    }
    std::vector<std::string> arguments{"bash", script.string()};
    for (int i = 1; i < argc; ++i) arguments.emplace_back(argv[i]);
    std::vector<char *> raw;
    for (auto &argument : arguments) raw.push_back(argument.data());
    raw.push_back(nullptr);
    execv("/bin/bash", raw.data());
    std::perror("BayHack launcher");
    return 1;
}
