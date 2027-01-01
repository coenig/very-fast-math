//============================================================================================================
// C O P Y R I G H T
//------------------------------------------------------------------------------------------------------------
/// \copyright (C) 2022 Robert Bosch GmbH. All rights reserved.
//============================================================================================================
/// @file

#include "term_logic.h"

using namespace vfm;

bool vfm::TermLogic::hasBooleanResult() const
{
   return true;
}

bool vfm::TermLogic::isTermLogic() const
{
   return true;
}

TermLogic::TermLogic(const std::vector<std::shared_ptr<Term>>& opds) : Term(opds)
{
}
