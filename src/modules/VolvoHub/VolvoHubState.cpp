#include "configuration.h"
#ifdef VOLVOHUB
#include "VolvoHubState.h"

namespace VolvoHub
{

portMUX_TYPE stateMux = portMUX_INITIALIZER_UNLOCKED;
State state = {};

State snapshot()
{
    portENTER_CRITICAL(&stateMux);
    State copy = state;
    portEXIT_CRITICAL(&stateMux);
    return copy;
}

} // namespace VolvoHub
#endif
