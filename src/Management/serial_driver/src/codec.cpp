#include "serial_driver/codec.hpp"

#include "serial_driver/codec/vision_decoder.hpp"
#include "serial_driver/codec/vision_encoder.hpp"

namespace serial_driver
{

std::unique_ptr<RxCodec> createRxCodec(const std::string & name)
{
    if (name == "vision_decoder") {
        return std::make_unique<VisionDecoder>();
    }
    return nullptr;
}

std::unique_ptr<TxCodec> createTxCodec(const std::string & name)
{
    if (name == "vision_encoder") {
        return std::make_unique<VisionEncoder>();
    }
    return nullptr;
}

}  // namespace serial_driver
