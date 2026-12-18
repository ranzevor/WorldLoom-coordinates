cmake_minimum_required(VERSION 3.21)
project(WorldLoomCoordinates LANGUAGES CXX)
find_package(WorldLoom CONFIG REQUIRED)
worldloom_native_extension(MANIFEST extension.json RUNTIME models.cpp)
