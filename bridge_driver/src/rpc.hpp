#pragma once
#include <utility>
#include "types.hpp"
#include "../../esp_now/common/radio.hpp"
#include <rcl/client.h>
#include <rcl/service.h>
#include <rcl/graph.h>
#include <functional>

namespace host {
// The radio header stores the name hash followed by the type hash, both big-endian.
using EndpointId = uint64_t;
inline EndpointId endpoint_id(uint32_t name, uint32_t type)
{
    return (uint64_t{name} << 32) | type;
}

class Rpc {
public:
    Rpc(rcl_node_t *node, std::string name, std::string type, bool remote,
        const rmw_qos_profile_t &quality = rmw_qos_profile_services_default)
        : name(std::move(name)), remote(remote), library(type),
          request(library, "_Request"), response(library, "_Response"), node_(node),
          support_(library.service_support()), quality_(quality)
    {
        if (!remote) {
            auto options = rcl_client_get_default_options();
            options.qos = quality_;
            check(rcl_client_init(&client_, node_, support_, this->name.c_str(), &options),
                  "client init");
        }
    }
    ~Rpc()
    {
        if (server_.impl) {
            auto result = rcl_service_fini(&server_, node_);
            (void)result;
        }
        if (client_.impl) {
            auto result = rcl_client_fini(&client_, node_);
            (void)result;
        }
    }
    std::function<void()> topology_changed;
    rcl_client_t *client_handle() { return client_.impl ? &client_ : nullptr; }
    rcl_service_t *server_handle() { return server_.impl ? &server_ : nullptr; }
    void expose(bool enabled)
    {
        if (enabled == bool(server_.impl)) return;
        if (topology_changed) topology_changed();
        if (enabled) {
            auto options = rcl_service_get_default_options();
            options.qos = quality_;
            check(rcl_service_init(&server_, node_, support_, name.c_str(), &options),
                  "server init");
        } else {
            check(rcl_service_fini(&server_, node_), "server fini");
        }
    }
    bool available()
    {
        bool result = false;
        check(rcl_service_server_is_available(node_, &client_, &result), "server available");
        return result;
    }
    bool take(rmw_request_id_t &header)
    {
        if (remote ? !server_.impl : !client_.impl) return false;
        auto result = remote ? rcl_take_request(&server_, &header, request.data)
                             : rcl_take_response(&client_, &header, response.data);
        if (result == (remote ? RCL_RET_SERVICE_TAKE_FAILED : RCL_RET_CLIENT_TAKE_FAILED)) return false;
        check(result, remote ? "take request" : "take response");
        return true;
    }
    int64_t call()
    {
        int64_t sequence;
        check(rcl_send_request(&client_, request.data, &sequence), "send request");
        return sequence;
    }
    void answer(rmw_request_id_t header)
    {
        check(rcl_send_response(&server_, &header, response.data), "send response");
    }
    std::string name;
    bool remote;
    TypeLibrary library;
    Message request, response;
    uint16_t operation = bridge::service_request;
    EndpointId endpoint = 0;
    bool is_action() const { return operation != bridge::service_request; }
    auto route() const { return std::make_pair(is_action(), endpoint); }
    bool conflict = false;
private:
    rcl_node_t *node_;
    const rosidl_service_type_support_t *support_;
    rmw_qos_profile_t quality_;
    rcl_service_t server_ = rcl_get_zero_initialized_service();
    rcl_client_t client_ = rcl_get_zero_initialized_client();
};
}
