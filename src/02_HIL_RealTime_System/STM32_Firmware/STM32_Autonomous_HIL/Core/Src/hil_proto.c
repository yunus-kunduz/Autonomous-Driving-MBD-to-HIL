#include "hil_proto.h"

// Checksum hesabı (Basit XOR yöntemi)
uint8_t HIL_Validate_Checksum(Autonomous_Data_t *data)
{
    // Python paket başlığı her zaman 0xAA'dır. Rastgele bir çerçeve
    // checksum tutsa bile kabul edilmemeli.
    if (data->header != 0xAAU)
    {
        return 0;
    }

    // Python tarafı checksum'ı paketteki TÜM baytların XOR'u olarak
    // hesaplıyor. Float'ın yalnızca alt baytını XOR'lamak yanlıştı.
    uint8_t calculated = data->header;
    const uint8_t *lane_error_bytes = (const uint8_t *)&data->lane_error;

    for(uint8_t i = 0; i < sizeof(data->lane_error); i++)
    {
        calculated ^= lane_error_bytes[i];
    }

    calculated ^= data->light_status;
    calculated ^= data->obs_flags;

    return (calculated == data->checksum);
}


