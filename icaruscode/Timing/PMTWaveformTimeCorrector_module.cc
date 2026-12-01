
#include "art/Framework/Core/EDProducer.h"
#include "art/Framework/Core/ModuleMacros.h"
#include "art/Framework/Principal/Event.h"

#include "canvas/Utilities/InputTag.h"
#include "fhiclcpp/ParameterSet.h"
#include "lardataobj/RawData/OpDetWaveform.h"

#include <vector>
#include <memory>
#include <cmath>
#include <stdexcept>

namespace icarus::timing 
{
class PMTWaveformTimeCorrector : public art::EDProducer 
{
public:
  explicit PMTWaveformTimeCorrector(fhicl::ParameterSet const& p) : EDProducer{p},
          fWaveformTag{p.get<art::InputTag>("WaveformTag")},
          fShiftTag{p.get<art::InputTag>("ShiftTag")}
  {
    consumes<std::vector<raw::OpDetWaveform>>(fWaveformTag);
    consumes<std::vector<double>>(fShiftTag);

    produces<std::vector<raw::OpDetWaveform>>();
  }

  void produce(art::Event& event) override {

    auto const& input = event.getProduct<std::vector<raw::OpDetWaveform>>(fWaveformTag);
    auto const& shifts = event.getProduct<std::vector<double>>(fShiftTag);

    auto output = std::make_unique<std::vector<raw::OpDetWaveform>>(input);

    for (auto& waveform : *output) {

      auto const channel = waveform.ChannelNumber();
      if (channel >= shifts.size()) throw std::runtime_error("PMT time shift: invalid channel");

      double const delta = shifts[channel];

      if (!std::isfinite(delta)) throw std::runtime_error("PMT time shift: non-finite offset");
      if (delta == 0.0) continue;
      
      //std::cout << "Changing waveform timestamp of PMT " << channel 
                //<< " by " << delta << " microseconds." << std::endl;
      waveform.SetTimeStamp(waveform.TimeStamp() + delta);
    }

    event.put(std::move(output));
  }

private:
  art::InputTag fWaveformTag;
  art::InputTag fShiftTag;
};
} // namespace icarus::timing

DEFINE_ART_MODULE(icarus::timing::PMTWaveformTimeCorrector)
