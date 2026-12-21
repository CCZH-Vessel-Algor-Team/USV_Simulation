// Test-only remote service advertiser: no robot, FCU, or request client.
#include <iostream>
#include <string>
#include <gz/msgs/boolean.pb.h>
#include <gz/msgs/empty.pb.h>
#include <gz/transport/Node.hh>

bool Reply(const gz::msgs::Empty &, gz::msgs::Boolean &reply)
{
  reply.set_data(true);
  return true;
}

int main(int argc, char **argv)
{
  if (argc != 2) return 2;
  gz::transport::Node node;
  if (!node.Advertise<gz::msgs::Empty, gz::msgs::Boolean>(argv[1], &Reply)) return 1;
  std::cout << "READY" << std::endl;
  std::string stop;
  std::getline(std::cin, stop);  // Parent keeps stdin open for this test's lifetime.
  return 0;
}
