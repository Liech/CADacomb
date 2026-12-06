#include "ChunkFactory.h"
#include "Chunk.h"

#include "Scene/ChunkLAYR.h"
#include "ChunkMAIN.h"
#include "Model/ChunkMATL.h"
#include "Render/ChunkNOTE.h"
#include "Model/ChunkPACK.h"
#include "Render/ChunkRCAM.h"
#include "Model/ChunkRGBA.h"
#include "Model/ChunkSIZE.h"
#include "Model/ChunkXYZI.h"
#include "Scene/ChunknGRP.h"
#include "Scene/ChunknSHP.h"
#include "Scene/ChunknTRN.h"
#include "Render/ChunkrOBJ.h"
#include "UnkownChunk.h"

namespace MagicaVoxImporter
{
    ChunkFactory::~ChunkFactory() {}

    std::unique_ptr<Chunk> ChunkFactory::make(const std::string& id)
    {
        if (id == "LAYR")
            return std::make_unique<ChunkLAYR>();
        else if (id == "MAIN")
            return std::make_unique<ChunkMAIN>();
        else if (id == "MATL")
            return std::make_unique<ChunkMATL>();
        else if (id == "nGRP")
            return std::make_unique<ChunknGRP>();
        else if (id == "nSHP")
            return std::make_unique<ChunknSHP>();
        else if (id == "nTRN")
            return std::make_unique<ChunknTRN>();
        else if (id == "PACK")
            return std::make_unique<ChunkPACK>();
        else if (id == "RGBA")
            return std::make_unique<ChunkRGBA>();
        else if (id == "SIZE")
            return std::make_unique<ChunkSIZE>();
        else if (id == "XYZI")
            return std::make_unique<ChunkXYZI>();
        else if (id == "rOBJ")
            return std::make_unique<ChunkrOBJ>();
        else if (id == "rCAM")
            return std::make_unique<ChunkRCAM>();
        else if (id == "NOTE")
            return std::make_unique<ChunkNOTE>();
        else
            return std::make_unique<UnkownChunk>();
    }
}