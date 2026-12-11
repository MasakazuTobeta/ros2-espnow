ARG ROS_DISTRO=jazzy
FROM ros:${ROS_DISTRO}-ros-base
RUN apt-get update && apt-get install -y --no-install-recommends \
    curl libxml2-utils libyaml-cpp-dev libcjson-dev python3-serial python3-pytest \
    && rm -rf /var/lib/apt/lists/*

# Cache the REP-149 schema for ament_xmllint in network-isolated test runs.
RUN schema_url=https://raw.githubusercontent.com/ros-infrastructure/rep/11ca24a41f31480dfb9562ba99f2a5b93d3ebda5/xsd \
    && curl -fsSL "$schema_url/package_format3.xsd" -o /usr/local/share/package_format3.xsd \
    && curl -fsSL "$schema_url/package_common.xsd" -o /usr/local/share/package_common.xsd \
    && xmlcatalog --noout --add system http://download.ros.org/schema/package_format3.xsd \
      file:///usr/local/share/package_format3.xsd /etc/xml/catalog
