/* 演示如何创建 GPU 环境、绑定路径回调并用 65 个待调度订单和 3 辆车调用 runClustered。 */
// Minimal raw-order entry point. The synthetic grid is an example provider.
// A real deployment supplies its own orders, vehicles, bindings and callbacks.
#include "drt.hpp"
#include "examples/grid_roads.hpp"
#include <iostream>

int main(int argc, char **argv) {
  try {
    using namespace src3_fixture;
    drt_example::Runtime gpu(argc > 1 ? argv[1] : ".", argc > 2 ? argv[2] : "");
    char name[512] = {};
    drt_example::checkCL(clGetDeviceInfo(gpu.gpu(), CL_DEVICE_NAME, sizeof(name), name, nullptr),
                         "GPU name");
    auto input = rawScenario(65, 3, 5);
    std::vector<drt::src3::VehicleView> vehicles;
    for (auto const &v : input.fleet) vehicles.push_back(v.view());
    Roads roads;
    RoutingScope scope(roads);
    drt::Engine engine{timeS, timeM, timeP};
    auto result = drt_example::runClustered(gpu.get(), engine, input.reqs.data(),
        drt_example::narrow(input.reqs.size()), vehicles, input.round, input.bindings(), 3);
    u64 fast = 0, edges = 0;
    for (auto const &cluster : result.clusters) {
      fast += cluster.fast;
      edges += cluster.edges;
    }
    std::cout << "GPU=" << name << " pending=65 clusters=" << result.clusters.size()
              << " pairs=" << result.cpu.pairs << " Fast=" << fast << " RV=" << edges
              << " launches=" << gpu.get().launches << " total_ms=" << result.totalMs << '\n';
    return 0;
  } catch (std::exception const &e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
